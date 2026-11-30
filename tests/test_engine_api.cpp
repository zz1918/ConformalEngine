#include "EngineAPI.hpp"

#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>

namespace {
std::string readTextFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) return {};
    std::ostringstream oss;
    oss << in.rdbuf();
    return oss.str();
}
} // namespace

int main() {
    ConformalEngine engine(32);

    const std::string config_json = readTextFile("assets/config/earth_params.json");
    if (config_json.empty() || !engine.loadConfigJSON(config_json)) {
        std::cerr << "Failed to load earth_params.json\n";
        return EXIT_FAILURE;
    }

    if (!engine.loadTopographySHFile("assets/compressed/topo_sh_l128.json")) {
        std::cerr << "Failed to load topo_sh_l128.json\n";
        return EXIT_FAILURE;
    }

    if (!engine.loadCompressedSDFFile("assets/compressed/coastline_sdf.bin")) {
        std::cerr << "Failed to load coastline_sdf.bin\n";
        return EXIT_FAILURE;
    }

    engine.stepSimulation(10);

    const std::size_t expected_len = static_cast<std::size_t>(engine.stride()) * engine.stride();
    for (int f = 0; f < 6; ++f) {
        if (engine.getFaceField(f, "u_wind").size() != expected_len ||
            engine.getFaceField(f, "v_wind").size() != expected_len ||
            engine.getFaceField(f, "sdf_coast").size() != expected_len ||
            engine.getFaceField(f, "topo_h").size() != expected_len) {
            std::cerr << "Face field size mismatch on face " << f << "\n";
            return EXIT_FAILURE;
        }
    }

    // Sample Pacific Ocean (0, -140) and Eurasian interior (52, 85)
    const ShipEnvironment ocean = engine.sampleShipEnvironment(0.0f, -140.0f);
    const ShipEnvironment land = engine.sampleShipEnvironment(52.0f, 85.0f);
    if (ocean.is_land || !land.is_land) {
        std::cerr << "Land/ocean classification mismatch: ocean.is_land=" << ocean.is_land
                  << " land.is_land=" << land.is_land << "\n";
        return EXIT_FAILURE;
    }
    if (!std::isfinite(ocean.wind_speed) || !std::isfinite(land.wind_speed)) {
        std::cerr << "Non-finite wind speed\n";
        return EXIT_FAILURE;
    }

    std::cout << "Phase 4 EngineAPI tests passed (ocean_wind=" << ocean.wind_speed
              << " m/s, land_topo=" << land.topo_h << " m)\n";
    return EXIT_SUCCESS;
}
