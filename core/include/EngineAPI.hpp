#pragma once

#include "atlas/ConformalCube.hpp"
#include "codec/QuadtreeSDF.hpp"
#include "codec/SphericalHarm.hpp"
#include "physics/ShallowWater.hpp"

#include <cstdint>
#include <string>
#include <vector>

struct ShipEnvironment {
    float wind_u_east = 0.0f;
    float wind_v_north = 0.0f;
    float wind_speed = 0.0f;
    float wind_bearing_deg = 0.0f;
    float topo_h = 0.0f;
    float sdf_coast = 0.0f;
    float temperature_k = 288.0f;
    bool is_land = false;
};

class ConformalEngine {
public:
    explicit ConformalEngine(int resolution = 128);

    int resolution() const;
    int haloWidth() const;
    int stride() const;

    bool loadConfigJSON(const std::string& json_text);
    bool loadCompressedSDF(std::uintptr_t ptr, std::size_t size);
    bool loadCompressedSDFFile(const std::string& path);
    bool loadTopographySH(const std::string& json_text);
    bool loadTopographySHFile(const std::string& path);

    void stepSimulation(int steps = 1);
    ShipEnvironment sampleShipEnvironment(float lat_deg, float lon_deg) const;

    const std::vector<float>& getFaceField(int face_id, const std::string& field) const;

private:
    ConformalCube cube_;
    QuadtreeSDF sdf_;
    SphericalHarm sh_;
    ShallowWaterSolver solver_;

    void applyPlanetaryFields();
};
