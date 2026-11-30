#include "EngineAPI.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace {
constexpr float kPi = 3.14159265358979323846f;

bool extractJsonNumber(const std::string& json, const std::string& key, float& out_val) {
    const std::string quoted = "\"" + key + "\"";
    const std::size_t key_pos = json.find(quoted);
    if (key_pos == std::string::npos) return false;
    const std::size_t colon = json.find(':', key_pos + quoted.size());
    if (colon == std::string::npos) return false;
    const char* start = json.c_str() + colon + 1;
    char* end = nullptr;
    const double val = std::strtod(start, &end);
    if (end == start) return false;
    out_val = static_cast<float>(val);
    return true;
}

float bilinearSample(const std::vector<float>& field, const ChartFace& face, float u, float v) {
    const float x = (u + 1.0f) * 0.5f * static_cast<float>(face.N - 1);
    const float y = (v + 1.0f) * 0.5f * static_cast<float>(face.N - 1);
    const int ix0 = std::clamp(static_cast<int>(std::floor(x)) + face.halo, face.halo, face.N + face.halo - 1);
    const int iy0 = std::clamp(static_cast<int>(std::floor(y)) + face.halo, face.halo, face.N + face.halo - 1);
    const int ix1 = std::min(ix0 + 1, face.N + face.halo - 1);
    const int iy1 = std::min(iy0 + 1, face.N + face.halo - 1);
    const float tx = std::clamp(x - std::floor(x), 0.0f, 1.0f);
    const float ty = std::clamp(y - std::floor(y), 0.0f, 1.0f);

    const float a = field[face.index(ix0, iy0)];
    const float b = field[face.index(ix1, iy0)];
    const float c = field[face.index(ix0, iy1)];
    const float d = field[face.index(ix1, iy1)];
    return (a * (1.0f - tx) + b * tx) * (1.0f - ty)
         + (c * (1.0f - tx) + d * tx) * ty;
}
} // namespace

ConformalEngine::ConformalEngine(int resolution)
    : cube_(resolution, 2), solver_(cube_) {}

int ConformalEngine::resolution() const { return cube_.resolution(); }
int ConformalEngine::haloWidth() const { return cube_.haloWidth(); }
int ConformalEngine::stride() const { return cube_.resolution() + 2 * cube_.haloWidth(); }

bool ConformalEngine::loadConfigJSON(const std::string& json_text) {
    AtmosphereParams params = solver_.params();
    bool any = false;
    any |= extractJsonNumber(json_text, "radius_m", params.radius_m);
    any |= extractJsonNumber(json_text, "omega_rad_s", params.omega_rad_s);
    any |= extractJsonNumber(json_text, "gravity_m_s2", params.gravity_m_s2);
    any |= extractJsonNumber(json_text, "dt_seconds", params.dt_seconds);
    any |= extractJsonNumber(json_text, "axial_tilt_deg", params.axial_tilt_deg);
    if (any) {
        solver_.setParams(params);
        solver_.initializeState();
    }
    return any;
}

bool ConformalEngine::loadCompressedSDF(std::uintptr_t ptr, std::size_t size) {
    if (!ptr || size == 0) return false;
    const auto* data = reinterpret_cast<const uint8_t*>(ptr);
    if (!sdf_.loadFromMemory(data, size)) return false;
    applyPlanetaryFields();
    return true;
}

bool ConformalEngine::loadCompressedSDFFile(const std::string& path) {
    if (!sdf_.loadFromFile(path)) return false;
    applyPlanetaryFields();
    return true;
}

bool ConformalEngine::loadTopographySH(const std::string& json_text) {
    if (!sh_.loadFromJSON(json_text)) return false;
    applyPlanetaryFields();
    return true;
}

bool ConformalEngine::loadTopographySHFile(const std::string& path) {
    if (!sh_.loadFromFile(path)) return false;
    applyPlanetaryFields();
    return true;
}

void ConformalEngine::applyPlanetaryFields() {
    if (!sh_.coefficients().empty()) {
        sh_.reconstructToCube(cube_);
    }
    if (!sdf_.tiles().empty()) {
        sdf_.decompressToCube(cube_);
    }
}

void ConformalEngine::stepSimulation(int steps) {
    const int n = std::max(1, steps);
    for (int i = 0; i < n; ++i) {
        solver_.step();
    }
}

ShipEnvironment ConformalEngine::sampleShipEnvironment(float lat_deg, float lon_deg) const {
    const float lat = lat_deg * (kPi / 180.0f);
    const float lon = lon_deg * (kPi / 180.0f);
    const float clat = std::cos(lat);
    const Vec3 p{
        clat * std::cos(lon),
        std::sin(lat),
        clat * std::sin(lon)
    };

    const int face_id = cube_.dominantFace(p);
    float u = 0.0f;
    float v = 0.0f;
    if (!cube_.inverseFromSphere(face_id, p, u, v)) {
        return {};
    }

    const ChartFace& f = cube_.face(face_id);
    const float u_w = bilinearSample(f.u_wind, f, u, v);
    const float v_w = bilinearSample(f.v_wind, f, u, v);

    Vec3 du_axis;
    Vec3 dv_axis;
    cube_.chartBasis(face_id, u, v, du_axis, dv_axis);
    const Vec3 wind_world = du_axis * u_w + dv_axis * v_w;

    // Geographic local East and North unit vectors
    Vec3 east = normalized(cross({0.0f, 1.0f, 0.0f}, p));
    if (dot(east, east) < 0.5f) {
        east = {1.0f, 0.0f, 0.0f};
    }
    const Vec3 north = normalized(cross(p, east));

    ShipEnvironment env;
    env.wind_u_east = dot(wind_world, east);
    env.wind_v_north = dot(wind_world, north);
    env.wind_speed = std::sqrt(env.wind_u_east * env.wind_u_east + env.wind_v_north * env.wind_v_north);

    float bearing = std::atan2(env.wind_u_east, env.wind_v_north) * (180.0f / kPi);
    if (bearing < 0.0f) bearing += 360.0f;
    env.wind_bearing_deg = bearing;

    env.topo_h = bilinearSample(f.topo_h, f, u, v);
    env.sdf_coast = bilinearSample(f.sdf_coast, f, u, v);
    env.temperature_k = bilinearSample(f.temp, f, u, v);
    env.is_land = (env.sdf_coast >= 0.0f);
    return env;
}

const std::vector<float>& ConformalEngine::getFaceField(int face_id, const std::string& field) const {
    const ChartFace& f = cube_.face(face_id);
    if (field == "u_wind") return f.u_wind;
    if (field == "v_wind") return f.v_wind;
    if (field == "sdf_coast") return f.sdf_coast;
    if (field == "topo_h") return f.topo_h;
    if (field == "geopot") return f.geopot;
    if (field == "temp") return f.temp;
    if (field == "lambda") return f.lambda;
    throw std::invalid_argument("Unknown face field: " + field);
}
