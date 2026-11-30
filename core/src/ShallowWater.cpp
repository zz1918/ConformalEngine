#include "physics/ShallowWater.hpp"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kPi = 3.14159265358979323846f;
}

ShallowWaterSolver::ShallowWaterSolver(ConformalCube& cube, const AtmosphereParams& params)
    : cube_(cube), halo_(cube), params_(params) {
    for (int f = 0; f < 6; ++f) {
        const std::size_t count = cube_.face(f).lambda.size();
        y0_[f].u.assign(count, 0.0f);
        y0_[f].v.assign(count, 0.0f);
        y0_[f].phi.assign(count, 0.0f);
        y0_[f].temp.assign(count, 0.0f);
        rhs_[f].u.assign(count, 0.0f);
        rhs_[f].v.assign(count, 0.0f);
        rhs_[f].phi.assign(count, 0.0f);
        rhs_[f].temp.assign(count, 0.0f);
    }
    initializeCoriolis();
    initializeState();
}

const AtmosphereParams& ShallowWaterSolver::params() const { return params_; }

void ShallowWaterSolver::setParams(const AtmosphereParams& params) {
    params_ = params;
    initializeCoriolis();
}

void ShallowWaterSolver::initializeCoriolis() {
    for (int face_id = 0; face_id < 6; ++face_id) {
        ChartFace& f = cube_.face(face_id);
        for (int iv = 0; iv < f.stride; ++iv) {
            for (int iu = 0; iu < f.stride; ++iu) {
                const float u = 2.0f * static_cast<float>(iu - f.halo) / static_cast<float>(f.N - 1) - 1.0f;
                const float v = 2.0f * static_cast<float>(iv - f.halo) / static_cast<float>(f.N - 1) - 1.0f;
                const Vec3 p = cube_.mapToSphere(face_id, u, v);
                f.coriolis[f.index(iu, iv)] = 2.0f * params_.omega_rad_s * p.y;
            }
        }
    }
}

void ShallowWaterSolver::initializeState() {
    const float dec_rad = params_.solar_declination_deg * (kPi / 180.0f);
    for (int face_id = 0; face_id < 6; ++face_id) {
        ChartFace& f = cube_.face(face_id);
        for (int iv = 0; iv < f.stride; ++iv) {
            for (int iu = 0; iu < f.stride; ++iu) {
                const float u = 2.0f * static_cast<float>(iu - f.halo) / static_cast<float>(f.N - 1) - 1.0f;
                const float v = 2.0f * static_cast<float>(iv - f.halo) / static_cast<float>(f.N - 1) - 1.0f;
                const Vec3 p = cube_.mapToSphere(face_id, u, v);
                const float lat = std::asin(std::clamp(p.y, -1.0f, 1.0f));
                const float cos_solar = std::cos(lat - dec_rad);
                const float solar_factor = cos_solar * cos_solar;

                const std::size_t idx = f.index(iu, iv);
                f.u_wind[idx] = 0.0f;
                f.v_wind[idx] = 0.0f;
                f.geopot[idx] = params_.base_geopotential + params_.solar_geopot_contrast * solar_factor;
                f.temp[idx] = 250.0f + 50.0f * solar_factor;
            }
        }
    }
    halo_.exchangeVectorField();
}

void ShallowWaterSolver::saveState(std::array<FaceState, 6>& dst) const {
    for (int f = 0; f < 6; ++f) {
        const ChartFace& src = cube_.face(f);
        dst[f].u = src.u_wind;
        dst[f].v = src.v_wind;
        dst[f].phi = src.geopot;
        dst[f].temp = src.temp;
    }
}

void ShallowWaterSolver::computeRHS() {
    halo_.exchangeVectorField();

    const float dec_rad = params_.solar_declination_deg * (kPi / 180.0f);
    const float R = params_.radius_m;
    const float inv_tau_rad = 1.0f / std::max(params_.radiative_timescale_s, 1.0f);

    for (int face_id = 0; face_id < 6; ++face_id) {
        const ChartFace& f = cube_.face(face_id);
        FaceState& out = rhs_[face_id];
        const float du = 2.0f / static_cast<float>(f.N - 1);
        const float inv_2du = 0.5f / du;
        const float inv_du2 = 1.0f / (du * du);

        for (int iv = f.halo; iv < f.N + f.halo; ++iv) {
            const float v_coord = 2.0f * static_cast<float>(iv - f.halo) / static_cast<float>(f.N - 1) - 1.0f;
            for (int iu = f.halo; iu < f.N + f.halo; ++iu) {
                const float u_coord = 2.0f * static_cast<float>(iu - f.halo) / static_cast<float>(f.N - 1) - 1.0f;

                const std::size_t c = f.index(iu, iv);
                const std::size_t xm = f.index(iu - 1, iv);
                const std::size_t xp = f.index(iu + 1, iv);
                const std::size_t ym = f.index(iu, iv - 1);
                const std::size_t yp = f.index(iu, iv + 1);

                const float lam = f.lambda[c];
                const float inv_Rlam = 1.0f / (R * lam);
                const float inv_Rlam2 = 1.0f / (R * lam * lam);
                const float inv_R2lam2 = inv_Rlam * inv_Rlam;

                const float u_w = f.u_wind[c];
                const float v_w = f.v_wind[c];
                const float phi = std::max(f.geopot[c], 1000.0f);
                const float temp = f.temp[c];

                // Chart-space derivatives
                const float du_du = (f.u_wind[xp] - f.u_wind[xm]) * inv_2du;
                const float du_dv = (f.u_wind[yp] - f.u_wind[ym]) * inv_2du;
                const float dv_du = (f.v_wind[xp] - f.v_wind[xm]) * inv_2du;
                const float dv_dv = (f.v_wind[yp] - f.v_wind[ym]) * inv_2du;

                const float phi_eff_xm = f.geopot[xm] + params_.gravity_m_s2 * params_.orography_scale * std::max(0.0f, f.topo_h[xm]);
                const float phi_eff_xp = f.geopot[xp] + params_.gravity_m_s2 * params_.orography_scale * std::max(0.0f, f.topo_h[xp]);
                const float phi_eff_ym = f.geopot[ym] + params_.gravity_m_s2 * params_.orography_scale * std::max(0.0f, f.topo_h[ym]);
                const float phi_eff_yp = f.geopot[yp] + params_.gravity_m_s2 * params_.orography_scale * std::max(0.0f, f.topo_h[yp]);

                const float dphi_du = (phi_eff_xp - phi_eff_xm) * inv_2du;
                const float dphi_dv = (phi_eff_yp - phi_eff_ym) * inv_2du;
                const float dT_du = (f.temp[xp] - f.temp[xm]) * inv_2du;
                const float dT_dv = (f.temp[yp] - f.temp[ym]) * inv_2du;

                // Conformal divergence: div(phi * V) = (1 / (R * lambda^2)) * (d_u(lambda*phi*u) + d_v(lambda*phi*v))
                const float flux_u_p = f.lambda[xp] * f.geopot[xp] * f.u_wind[xp];
                const float flux_u_m = f.lambda[xm] * f.geopot[xm] * f.u_wind[xm];
                const float flux_v_p = f.lambda[yp] * f.geopot[yp] * f.v_wind[yp];
                const float flux_v_m = f.lambda[ym] * f.geopot[ym] * f.v_wind[ym];
                const float div_phi_v = inv_Rlam2 * ((flux_u_p - flux_u_m) * inv_2du + (flux_v_p - flux_v_m) * inv_2du);

                // Conformal Laplacian: (1 / (R*lambda)^2) * (d2/du2 + d2/dv2)
                const float lap_u = inv_R2lam2 * inv_du2 * (f.u_wind[xp] + f.u_wind[xm] + f.u_wind[yp] + f.u_wind[ym] - 4.0f * u_w);
                const float lap_v = inv_R2lam2 * inv_du2 * (f.v_wind[xp] + f.v_wind[xm] + f.v_wind[yp] + f.v_wind[ym] - 4.0f * v_w);
                const float lap_phi = inv_R2lam2 * inv_du2 * (f.geopot[xp] + f.geopot[xm] + f.geopot[yp] + f.geopot[ym] - 4.0f * phi);
                const float lap_T = inv_R2lam2 * inv_du2 * (f.temp[xp] + f.temp[xm] + f.temp[yp] + f.temp[ym] - 4.0f * temp);

                // Energy-conserving conformal metric acceleration terms
                const float a_metric_u = v_w * inv_Rlam * (v_w * f.dln_du[c] - u_w * f.dln_dv[c]);
                const float a_metric_v = u_w * inv_Rlam * (u_w * f.dln_dv[c] - v_w * f.dln_du[c]);

                const float cor = f.coriolis[c];
                const float drag = (f.sdf_coast[c] >= 0.0f) ? params_.drag_land_s_inv : params_.drag_ocean_s_inv;

                // Solar radiative equilibrium
                const Vec3 p = cube_.mapToSphere(face_id, u_coord, v_coord);
                const float lat = std::asin(std::clamp(p.y, -1.0f, 1.0f));
                const float cos_sol = std::cos(lat - dec_rad);
                const float sol2 = cos_sol * cos_sol;
                const float phi_eq = params_.base_geopotential + params_.solar_geopot_contrast * sol2;
                const float temp_eq = 250.0f + 50.0f * sol2;

                out.u[c] = -inv_Rlam * (u_w * du_du + v_w * du_dv + dphi_du)
                         + a_metric_u + cor * v_w - drag * u_w + params_.diffusion_coeff * lap_u;

                out.v[c] = -inv_Rlam * (u_w * dv_du + v_w * dv_dv + dphi_dv)
                         + a_metric_v - cor * u_w - drag * v_w + params_.diffusion_coeff * lap_v;

                out.phi[c] = -div_phi_v + (phi_eq - phi) * inv_tau_rad + params_.diffusion_coeff * lap_phi;

                out.temp[c] = -inv_Rlam * (u_w * dT_du + v_w * dT_dv)
                            + (temp_eq - temp) * inv_tau_rad + params_.diffusion_coeff * lap_T;
            }
        }
    }
}

void ShallowWaterSolver::applyStage(const std::array<FaceState, 6>& base, float w_base, float w_cur, float dt) {
    for (int face_id = 0; face_id < 6; ++face_id) {
        ChartFace& f = cube_.face(face_id);
        const FaceState& b = base[face_id];
        const FaceState& r = rhs_[face_id];
        for (int iv = f.halo; iv < f.N + f.halo; ++iv) {
            for (int iu = f.halo; iu < f.N + f.halo; ++iu) {
                const std::size_t c = f.index(iu, iv);
                f.u_wind[c] = std::clamp(w_base * b.u[c] + w_cur * (f.u_wind[c] + dt * r.u[c]), -150.0f, 150.0f);
                f.v_wind[c] = std::clamp(w_base * b.v[c] + w_cur * (f.v_wind[c] + dt * r.v[c]), -150.0f, 150.0f);
                f.geopot[c] = std::max(1000.0f, w_base * b.phi[c] + w_cur * (f.geopot[c] + dt * r.phi[c]));
                f.temp[c] = std::clamp(w_base * b.temp[c] + w_cur * (f.temp[c] + dt * r.temp[c]), 150.0f, 350.0f);
            }
        }
    }
}

void ShallowWaterSolver::step(float dt_seconds) {
    const float dt = (dt_seconds > 0.0f) ? dt_seconds : params_.dt_seconds;
    saveState(y0_);

    // SSP-RK3
    computeRHS();
    applyStage(y0_, 0.0f, 1.0f, dt);

    computeRHS();
    applyStage(y0_, 0.75f, 0.25f, dt);

    computeRHS();
    applyStage(y0_, 1.0f / 3.0f, 2.0f / 3.0f, dt);

    halo_.exchangeVectorField();
}

double ShallowWaterSolver::totalMass() const {
    double sum = 0.0;
    for (int face_id = 0; face_id < 6; ++face_id) {
        const ChartFace& f = cube_.face(face_id);
        const double du = 2.0 / static_cast<double>(f.N - 1);
        const double area_scale = du * du * static_cast<double>(params_.radius_m) * static_cast<double>(params_.radius_m);
        for (int iv = f.halo; iv < f.N + f.halo; ++iv) {
            for (int iu = f.halo; iu < f.N + f.halo; ++iu) {
                const std::size_t c = f.index(iu, iv);
                const double lam = static_cast<double>(f.lambda[c]);
                sum += static_cast<double>(f.geopot[c]) * lam * lam * area_scale;
            }
        }
    }
    return sum;
}

double ShallowWaterSolver::totalKineticEnergy() const {
    double sum = 0.0;
    for (int face_id = 0; face_id < 6; ++face_id) {
        const ChartFace& f = cube_.face(face_id);
        const double du = 2.0 / static_cast<double>(f.N - 1);
        const double area_scale = du * du * static_cast<double>(params_.radius_m) * static_cast<double>(params_.radius_m);
        for (int iv = f.halo; iv < f.N + f.halo; ++iv) {
            for (int iu = f.halo; iu < f.N + f.halo; ++iu) {
                const std::size_t c = f.index(iu, iv);
                const double lam = static_cast<double>(f.lambda[c]);
                const double u = static_cast<double>(f.u_wind[c]);
                const double v = static_cast<double>(f.v_wind[c]);
                sum += 0.5 * static_cast<double>(f.geopot[c]) * (u * u + v * v) * lam * lam * area_scale;
            }
        }
    }
    return sum;
}
