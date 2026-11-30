#include "atlas/ConformalCube.hpp"
#include "codec/QuadtreeSDF.hpp"
#include "codec/SphericalHarm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kEarthRadiusM = 6371000.0f;

float degToRad(float deg) {
    return deg * (kPi / 180.0f);
}

Vec3 latLonToSphere(float lat_deg, float lon_deg) {
    const float lat = degToRad(lat_deg);
    const float lon = degToRad(lon_deg);
    const float clat = std::cos(lat);
    return {
        clat * std::cos(lon),
        std::sin(lat),
        clat * std::sin(lon)
    };
}

float sphericalBlob(const Vec3& p, float lat_deg, float lon_deg, float radius_deg, float height_m, float anisotropy = 1.0f) {
    const Vec3 c = latLonToSphere(lat_deg, lon_deg);
    const float cos_d = std::clamp(dot(p, c), -1.0f, 1.0f);
    const float angle = std::acos(cos_d);
    const float r = degToRad(radius_deg);
    const float scaled = angle / std::max(r, 1e-4f);
    const float d2 = scaled * scaled * anisotropy;
    return height_m * std::exp(-d2);
}

float earthHeightMeters(const Vec3& p) {
    // Ocean baseline (~-3800 m)
    float h = -3800.0f;

    // Continents (broad Gaussian/harmonic landmasses approximating Earth's geography)
    // Eurasia
    h += sphericalBlob(p, 52.0f, 80.0f, 34.0f, 4600.0f);
    h += sphericalBlob(p, 50.0f, 15.0f, 18.0f, 4100.0f);
    h += sphericalBlob(p, 35.0f, 105.0f, 20.0f, 4400.0f);
    h += sphericalBlob(p, 22.0f, 78.0f, 12.0f, 4100.0f);
    h += sphericalBlob(p, 32.0f, 88.0f, 10.0f, 3500.0f); // Tibetan plateau

    // Africa (including Cape of Good Hope around -34.5, 19.0)
    h += sphericalBlob(p, 12.0f, 18.0f, 22.0f, 4500.0f);
    h += sphericalBlob(p, -15.0f, 24.0f, 17.0f, 4300.0f);
    h += sphericalBlob(p, -31.0f, 22.0f, 7.0f, 3900.0f);

    // North America
    h += sphericalBlob(p, 48.0f, -102.0f, 24.0f, 4500.0f);
    h += sphericalBlob(p, 38.0f, -95.0f, 16.0f, 4100.0f);
    h += sphericalBlob(p, 64.0f, -150.0f, 10.0f, 3800.0f);

    // South America (tapering down to Strait of Magellan around -52.5, -70.0)
    h += sphericalBlob(p, -12.0f, -58.0f, 20.0f, 4500.0f);
    h += sphericalBlob(p, -34.0f, -66.0f, 11.0f, 4000.0f);
    h += sphericalBlob(p, -49.0f, -70.0f, 5.5f, 3850.0f);

    // Australia
    h += sphericalBlob(p, -25.0f, 134.0f, 14.0f, 4200.0f);

    // Antarctica
    h += sphericalBlob(p, -82.0f, 0.0f, 18.0f, 5200.0f);

    // Subtle multi-frequency coastline detail
    const float detail = 380.0f * std::sin(7.0f * p.x + 3.0f * p.z) * std::cos(6.0f * p.y)
                       + 220.0f * std::sin(13.0f * p.z - 9.0f * p.x) * std::sin(11.0f * p.y);
    return h + detail;
}

float earthCoastlineSDF(const Vec3& p) {
    const float h = earthHeightMeters(p);
    // Estimate surface gradient magnitude ||grad_S2 h|| via finite differences on S^2
    constexpr float eps = 1e-3f;
    Vec3 t1 = normalized(cross(p, {0.0f, 1.0f, 0.0f}));
    if (dot(t1, t1) < 0.5f) {
        t1 = normalized(cross(p, {1.0f, 0.0f, 0.0f}));
    }
    const Vec3 t2 = normalized(cross(p, t1));

    const float dh1 = (earthHeightMeters(normalized(p + t1 * eps)) -
                       earthHeightMeters(normalized(p - t1 * eps))) / (2.0f * eps * kEarthRadiusM);
    const float dh2 = (earthHeightMeters(normalized(p + t2 * eps)) -
                       earthHeightMeters(normalized(p - t2 * eps))) / (2.0f * eps * kEarthRadiusM);
    const float grad_mag = std::max(std::sqrt(dh1 * dh1 + dh2 * dh2), 1e-3f);
    return h / grad_mag;
}
} // namespace

int main(int argc, char** argv) {
    std::string out_dir = "assets/compressed";
    if (argc > 1) {
        out_dir = argv[1];
    }

    std::filesystem::create_directories(out_dir);
    const std::string sh_path = (std::filesystem::path(out_dir) / "topo_sh_l128.json").string();
    const std::string sdf_path = (std::filesystem::path(out_dir) / "coastline_sdf.bin").string();

    std::cout << "Projecting global topography onto Spherical Harmonics (L=128)...\n";
    SphericalHarm sh;
    sh.projectFromFunction(earthHeightMeters, 128, 192, 384);
    if (!sh.saveToFile(sh_path, 1)) {
        std::cerr << "Failed to write " << sh_path << "\n";
        return EXIT_FAILURE;
    }
    const auto sh_bytes = std::filesystem::file_size(sh_path);
    std::cout << "Wrote " << sh_path << " (" << sh_bytes << " bytes)\n";

    std::cout << "Building quadtree-culled coastline SDF...\n";
    ConformalCube cube(64, 2);
    QuadtreeSDF sdf;
    if (!sdf.buildFromFunction(cube, earthCoastlineSDF, 4, 32, 250000.0f)) {
        std::cerr << "Failed to build QuadtreeSDF\n";
        return EXIT_FAILURE;
    }
    if (!sdf.saveToFile(sdf_path)) {
        std::cerr << "Failed to write " << sdf_path << "\n";
        return EXIT_FAILURE;
    }
    const auto sdf_bytes = std::filesystem::file_size(sdf_path);
    std::cout << "Wrote " << sdf_path << " (" << sdf_bytes << " bytes, "
              << sdf.tiles().size() << " leaf tiles)\n";

    return EXIT_SUCCESS;
}
