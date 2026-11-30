#pragma once

#include "atlas/ConformalCube.hpp"
#include "atlas/HaloExchange.hpp"

#include <array>
#include <vector>

struct AtmosphereParams {
    float radius_m = 6371000.0f;
    float omega_rad_s = 7.292115e-5f;
    float gravity_m_s2 = 9.80665f;
    float dt_seconds = 180.0f;
    float base_geopotential = 80000.0f;      // g * H0 (~8.16 km equivalent depth)
    float solar_geopot_contrast = 6000.0f;   // Equator-to-pole thermal forcing
    float axial_tilt_deg = 23.44f;
    float solar_declination_deg = 0.0f;
    float radiative_timescale_s = 86400.0f * 2.0f;
    float drag_land_s_inv = 1.0f / (86400.0f * 1.5f);
    float drag_ocean_s_inv = 1.0f / (86400.0f * 5.0f);
    float diffusion_coeff = 2.5e5f;
    float orography_scale = 0.15f;
};

class ShallowWaterSolver {
public:
    ShallowWaterSolver(ConformalCube& cube, const AtmosphereParams& params = {});

    void initializeState();
    void step(float dt_seconds = -1.0f);

    const AtmosphereParams& params() const;
    void setParams(const AtmosphereParams& params);

    double totalMass() const;
    double totalKineticEnergy() const;

private:
    struct FaceState {
        std::vector<float> u;
        std::vector<float> v;
        std::vector<float> phi;
        std::vector<float> temp;
    };

    ConformalCube& cube_;
    HaloExchange halo_;
    AtmosphereParams params_;

    std::array<FaceState, 6> y0_;
    std::array<FaceState, 6> rhs_;

    void initializeCoriolis();
    void saveState(std::array<FaceState, 6>& dst) const;
    void computeRHS();
    void applyStage(const std::array<FaceState, 6>& base, float w_base, float w_cur, float dt);
};
