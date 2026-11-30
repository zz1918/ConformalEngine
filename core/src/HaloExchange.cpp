#include "atlas/HaloExchange.hpp"

#include <algorithm>
#include <cmath>

HaloExchange::HaloExchange(ConformalCube& cube) : cube_(cube) {}

static int adjacentFace(ConformalCube& cube, int target_face, const Vec3& point) {
    int result = -1;
    float best = -2.0f;
    for (int face_id = 0; face_id < 6; ++face_id) {
        if (face_id == target_face) continue;
        const float value = dot(point, cube.normal(face_id));
        if (value > best) {
            best = value;
            result = face_id;
        }
    }
    return result;
}

static float bilinearField(const std::vector<float>& field, const ChartFace& face, float u, float v) {
    float x = (u + 1.0f) * 0.5f * static_cast<float>(face.N - 1);
    float y = (v + 1.0f) * 0.5f * static_cast<float>(face.N - 1);
    int x0 = static_cast<int>(std::floor(x));
    int y0 = static_cast<int>(std::floor(y));
    int x1 = x0 + 1;
    int y1 = y0 + 1;
    x0 = std::clamp(x0 + face.halo, face.halo, face.N + face.halo - 1);
    x1 = std::clamp(x1 + face.halo, face.halo, face.N + face.halo - 1);
    y0 = std::clamp(y0 + face.halo, face.halo, face.N + face.halo - 1);
    y1 = std::clamp(y1 + face.halo, face.halo, face.N + face.halo - 1);
    const float tx = std::clamp(x - std::floor(x), 0.0f, 1.0f);
    const float ty = std::clamp(y - std::floor(y), 0.0f, 1.0f);
    const float a = field[face.index(x0, y0)];
    const float b = field[face.index(x1, y0)];
    const float c = field[face.index(x0, y1)];
    const float d = field[face.index(x1, y1)];
    return (a * (1.0f - tx) + b * tx) * (1.0f - ty)
         + (c * (1.0f - tx) + d * tx) * ty;
}

void HaloExchange::exchange() {
    for (int target_face = 0; target_face < 6; ++target_face) {
        ChartFace& target = cube_.face(target_face);
        for (int iv = 0; iv < target.stride; ++iv) {
            for (int iu = 0; iu < target.stride; ++iu) {
                if (iu >= target.halo && iu < target.N + target.halo &&
                    iv >= target.halo && iv < target.N + target.halo) {
                    continue;
                }
                const float u = 2.0f * static_cast<float>(iu - target.halo) /
                                static_cast<float>(target.N - 1) - 1.0f;
                const float v = 2.0f * static_cast<float>(iv - target.halo) /
                                static_cast<float>(target.N - 1) - 1.0f;
                const Vec3 point = cube_.mapToSphere(target_face, u, v);
                int source_face = cube_.dominantFace(point);
                if (source_face == target_face) {
                    source_face = adjacentFace(cube_, target_face, point);
                }
                if (source_face == target_face) continue;

                float su = 0.0f;
                float sv = 0.0f;
                if (!cube_.inverseFromSphere(source_face, point, su, sv)) continue;
                const ChartFace& source = cube_.face(source_face);
                const std::size_t i = target.index(iu, iv);
                target.lambda[i] = bilinearField(source.lambda, source, su, sv);
                target.topo_h[i] = bilinearField(source.topo_h, source, su, sv);
                target.sdf_coast[i] = bilinearField(source.sdf_coast, source, su, sv);
                target.coriolis[i] = bilinearField(source.coriolis, source, su, sv);
                target.temp[i] = bilinearField(source.temp, source, su, sv);
                target.geopot[i] = bilinearField(source.geopot, source, su, sv);
            }
        }
    }
}

void HaloExchange::exchangeVectorField() {
    exchange();

    for (int target_face = 0; target_face < 6; ++target_face) {
        ChartFace& target = cube_.face(target_face);
        for (int iv = 0; iv < target.stride; ++iv) {
            for (int iu = 0; iu < target.stride; ++iu) {
                if (iu >= target.halo && iu < target.N + target.halo &&
                    iv >= target.halo && iv < target.N + target.halo) {
                    continue;
                }
                const float u = 2.0f * static_cast<float>(iu - target.halo) /
                                static_cast<float>(target.N - 1) - 1.0f;
                const float v = 2.0f * static_cast<float>(iv - target.halo) /
                                static_cast<float>(target.N - 1) - 1.0f;
                const Vec3 point = cube_.mapToSphere(target_face, u, v);
                int source_face = cube_.dominantFace(point);
                if (source_face == target_face) {
                    source_face = adjacentFace(cube_, target_face, point);
                }

                float su = 0.0f;
                float sv = 0.0f;
                if (!cube_.inverseFromSphere(source_face, point, su, sv)) continue;
                const ChartFace& source = cube_.face(source_face);
                const float source_u = bilinearField(source.u_wind, source, su, sv);
                const float source_v = bilinearField(source.v_wind, source, su, sv);

                Vec3 source_du;
                Vec3 source_dv;
                cube_.chartBasis(source_face, su, sv, source_du, source_dv);
                const Vec3 world =
                    source_du * source_u + source_dv * source_v;

                Vec3 target_du;
                Vec3 target_dv;
                cube_.chartBasis(target_face, u, v, target_du, target_dv);
                const std::size_t i = target.index(iu, iv);
                target.u_wind[i] = dot(world, target_du);
                target.v_wind[i] = dot(world, target_dv);
            }
        }
    }
}
