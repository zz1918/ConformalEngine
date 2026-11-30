#include "atlas/ConformalCube.hpp"
#include "physics/ShallowWater.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>

int main() {
    ConformalCube cube(32, 2);
    ShallowWaterSolver solver(cube);

    // 1. Mass conservation check under pure adiabatic (no radiative forcing) evolution
    AtmosphereParams adiabatic = solver.params();
    adiabatic.radiative_timescale_s = 1e12f;
    adiabatic.drag_land_s_inv = 0.0f;
    adiabatic.drag_ocean_s_inv = 0.0f;
    adiabatic.diffusion_coeff = 0.0f;
    solver.setParams(adiabatic);
    solver.initializeState();

    const double initial_mass = solver.totalMass();
    for (int step = 0; step < 20; ++step) {
        solver.step(120.0f);
    }
    const double final_mass = solver.totalMass();
    const double rel_mass_error = std::fabs(final_mass - initial_mass) / initial_mass;
    if (!std::isfinite(final_mass) || rel_mass_error > 1e-2) {
        std::cerr << "Mass conservation failed: rel_error=" << rel_mass_error << "\n";
        return EXIT_FAILURE;
    }

    // 2. Thermally forced circulation + Coriolis deflection check
    AtmosphereParams forced;
    forced.dt_seconds = 180.0f;
    forced.radiative_timescale_s = 86400.0f;
    solver.setParams(forced);
    solver.initializeState();

    for (int step = 0; step < 60; ++step) {
        solver.step(180.0f);
    }

    const double ke = solver.totalKineticEnergy();
    if (!std::isfinite(ke) || ke <= 0.0) {
        std::cerr << "Thermally forced circulation failed to spin up kinetic energy: ke=" << ke << "\n";
        return EXIT_FAILURE;
    }

    // Check mid-latitude geostrophic/Coriolis zonal wind development (trade winds / westerlies)
    // On face 4 (+Z), iu = N/2 (lon = 0), iv > N/2 is Northern Hemisphere (+Y),
    // where poleward pressure gradient (dPhi/dv < 0) + Coriolis produces non-zero zonal wind (u_wind).
    const ChartFace& f4 = cube.face(4);
    const int iu_mid = f4.halo + f4.N / 2;
    const int iv_nh = f4.halo + (3 * f4.N) / 4;
    const float u_nh = f4.u_wind[f4.index(iu_mid, iv_nh)];
    const float v_nh = f4.v_wind[f4.index(iu_mid, iv_nh)];
    if (!std::isfinite(u_nh) || !std::isfinite(v_nh) || std::fabs(u_nh) < 1e-3f) {
        std::cerr << "Coriolis zonal deflection check failed: u_nh=" << u_nh
                  << " v_nh=" << v_nh << "\n";
        return EXIT_FAILURE;
    }

    // Check Southern Hemisphere symmetry (antisymmetric v_wind, symmetric u_wind)
    const int iv_sh = f4.halo + f4.N / 4;
    const float u_sh = f4.u_wind[f4.index(iu_mid, iv_sh)];
    if (u_nh * u_sh <= 0.0f) {
        std::cerr << "Hemispheric Coriolis symmetry check failed: u_nh=" << u_nh
                  << " u_sh=" << u_sh << "\n";
        return EXIT_FAILURE;
    }

    std::cout << "Phase 3 atmospheric circulation tests passed (rel_mass_err="
              << rel_mass_error << ", u_nh=" << u_nh << " m/s)\n";
    return EXIT_SUCCESS;
}
