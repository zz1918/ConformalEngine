#include "atlas/ConformalCube.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

Vec3 Vec3::operator+(const Vec3& b) const { return {x + b.x, y + b.y, z + b.z}; }
Vec3 Vec3::operator-(const Vec3& b) const { return {x - b.x, y - b.y, z - b.z}; }
Vec3 Vec3::operator*(float s) const { return {x * s, y * s, z * s}; }

float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

Vec3 normalized(const Vec3& v) {
    const float length = std::sqrt(dot(v, v));
    if (length == 0.0f) {
        return {};
    }
    return v * (1.0f / length);
}

std::size_t ChartFace::index(int iu, int iv) const {
    return static_cast<std::size_t>(iv) * static_cast<std::size_t>(stride)
         + static_cast<std::size_t>(iu);
}

ConformalCube::ConformalCube(int interior_resolution, int halo_width)
    : N_(interior_resolution), halo_(halo_width) {
    if (N_ < 2 || halo_ < 1) {
        throw std::invalid_argument("ConformalCube requires N >= 2 and halo >= 1");
    }
    for (int face_id = 0; face_id < 6; ++face_id) {
        initializeFace(face_id);
    }
}

int ConformalCube::resolution() const { return N_; }
int ConformalCube::haloWidth() const { return halo_; }

const ChartFace& ConformalCube::face(int face_id) const {
    if (face_id < 0 || face_id >= 6) {
        throw std::out_of_range("face_id must be in [0, 5]");
    }
    return faces_[face_id];
}

ChartFace& ConformalCube::face(int face_id) {
    if (face_id < 0 || face_id >= 6) {
        throw std::out_of_range("face_id must be in [0, 5]");
    }
    return faces_[face_id];
}

Vec3 ConformalCube::normal(int face_id) const {
    switch (face_id) {
        case 0: return {1.0f, 0.0f, 0.0f};
        case 1: return {-1.0f, 0.0f, 0.0f};
        case 2: return {0.0f, 1.0f, 0.0f};
        case 3: return {0.0f, -1.0f, 0.0f};
        case 4: return {0.0f, 0.0f, 1.0f};
        default: return {0.0f, 0.0f, -1.0f};
    }
}

Vec3 ConformalCube::rightAxis(int face_id) const {
    switch (face_id) {
        case 0: return {0.0f, 0.0f, -1.0f};
        case 1: return {0.0f, 0.0f, 1.0f};
        case 2: return {1.0f, 0.0f, 0.0f};
        case 3: return {1.0f, 0.0f, 0.0f};
        case 4: return {1.0f, 0.0f, 0.0f};
        default: return {-1.0f, 0.0f, 0.0f};
    }
}

Vec3 ConformalCube::upAxis(int face_id) const {
    switch (face_id) {
        case 0:
        case 1:
        case 4:
        case 5: return {0.0f, 1.0f, 0.0f};
        case 2: return {0.0f, 0.0f, 1.0f};
        default: return {0.0f, 0.0f, -1.0f};
    }
}

Vec3 ConformalCube::mapToSphere(int face_id, float u, float v) const {
    const Vec3 tangent = normal(face_id)
                       + rightAxis(face_id) * u
                       + upAxis(face_id) * v;
    const float norm = 1.0f + u * u + v * v;
    return normalized(tangent * (2.0f / norm) - normal(face_id));
}

bool ConformalCube::inverseFromSphere(int face_id, const Vec3& point, float& u, float& v) const {
    const Vec3 p = normalized(point);
    const float denominator = 1.0f + dot(p, normal(face_id));
    if (denominator < 1e-5f) {
        return false;
    }
    const float scale = 1.0f / denominator;
    const Vec3 tangent = p * scale - normal(face_id);
    u = dot(tangent, rightAxis(face_id));
    v = dot(tangent, upAxis(face_id));
    return std::isfinite(u) && std::isfinite(v);
}

float ConformalCube::scaleFactor(int face_id, float u, float v) const {
    (void)face_id;
    return 2.0f / (1.0f + u * u + v * v);
}

void ConformalCube::chartBasis(int face_id, float u, float v, Vec3& du_axis, Vec3& dv_axis) const {
    constexpr float epsilon = 1e-5f;
    const Vec3 p_u_minus = mapToSphere(face_id, u - epsilon, v);
    const Vec3 p_u_plus = mapToSphere(face_id, u + epsilon, v);
    const Vec3 p_v_minus = mapToSphere(face_id, u, v - epsilon);
    const Vec3 p_v_plus = mapToSphere(face_id, u, v + epsilon);
    du_axis = normalized(p_u_plus - p_u_minus);
    dv_axis = normalized(p_v_plus - p_v_minus);
}

int ConformalCube::dominantFace(const Vec3& point) const {
    const Vec3 p = normalized(point);
    int result = 0;
    float best = dot(p, normal(0));
    for (int face_id = 1; face_id < 6; ++face_id) {
        const float value = dot(p, normal(face_id));
        if (value > best) {
            best = value;
            result = face_id;
        }
    }
    return result;
}

void ConformalCube::initializeFace(int face_id) {
    ChartFace& f = faces_[face_id];
    f.face_id = face_id;
    f.N = N_;
    f.halo = halo_;
    f.stride = N_ + 2 * halo_;

    const std::size_t count = static_cast<std::size_t>(f.stride) * f.stride;
    f.lambda.assign(count, 1.0f);
    f.dln_du.assign(count, 0.0f);
    f.dln_dv.assign(count, 0.0f);
    f.coriolis.assign(count, 0.0f);
    f.topo_h.assign(count, 0.0f);
    f.sdf_coast.assign(count, 0.0f);
    f.u_wind.assign(count, 0.0f);
    f.v_wind.assign(count, 0.0f);
    f.geopot.assign(count, 0.0f);
    f.temp.assign(count, 0.0f);

    for (int iv = 0; iv < f.stride; ++iv) {
        for (int iu = 0; iu < f.stride; ++iu) {
            const float u = 2.0f * static_cast<float>(iu - halo_) /
                            static_cast<float>(N_ - 1) - 1.0f;
            const float v = 2.0f * static_cast<float>(iv - halo_) /
                            static_cast<float>(N_ - 1) - 1.0f;
            const float r2 = u * u + v * v;
            const float lambda = 2.0f / (1.0f + r2);
            const std::size_t i = f.index(iu, iv);
            f.lambda[i] = lambda;
            f.dln_du[i] = -2.0f * u / (1.0f + r2);
            f.dln_dv[i] = -2.0f * v / (1.0f + r2);
        }
    }
}
