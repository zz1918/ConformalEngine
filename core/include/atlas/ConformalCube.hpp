#pragma once

#include <array>
#include <cstddef>
#include <vector>

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    Vec3 operator+(const Vec3& b) const;
    Vec3 operator-(const Vec3& b) const;
    Vec3 operator*(float s) const;
};

Vec3 cross(const Vec3& a, const Vec3& b);
float dot(const Vec3& a, const Vec3& b);
Vec3 normalized(const Vec3& v);

struct ChartFace {
    int face_id = 0;
    int N = 0;
    int halo = 0;
    int stride = 0;

    std::vector<float> lambda;
    std::vector<float> dln_du;
    std::vector<float> dln_dv;
    std::vector<float> coriolis;
    std::vector<float> topo_h;
    std::vector<float> sdf_coast;
    std::vector<float> u_wind;
    std::vector<float> v_wind;
    std::vector<float> geopot;
    std::vector<float> temp;

    std::size_t index(int iu, int iv) const;
};

class ConformalCube {
public:
    explicit ConformalCube(int interior_resolution = 256, int halo_width = 2);

    int resolution() const;
    int haloWidth() const;
    const ChartFace& face(int face_id) const;
    ChartFace& face(int face_id);

    Vec3 normal(int face_id) const;
    Vec3 rightAxis(int face_id) const;
    Vec3 upAxis(int face_id) const;

    Vec3 mapToSphere(int face_id, float u, float v) const;
    bool inverseFromSphere(int face_id, const Vec3& point, float& u, float& v) const;
    float scaleFactor(int face_id, float u, float v) const;
    void chartBasis(int face_id, float u, float v, Vec3& du_axis, Vec3& dv_axis) const;
    int dominantFace(const Vec3& point) const;

private:
    int N_;
    int halo_;
    std::array<ChartFace, 6> faces_;

    void initializeFace(int face_id);
};
