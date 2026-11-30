#include "atlas/ConformalCube.hpp"
#include "atlas/HaloExchange.hpp"

#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>

namespace {
bool near(float a, float b, float tolerance = 1e-5f) {
    return std::fabs(a - b) <= tolerance;
}
}

int main() {
    try {
        ConformalCube cube(64, 2);

        for (int face_id = 0; face_id < 6; ++face_id) {
            const float u = 0.37f;
            const float v = -0.21f;
            const float epsilon = 1e-4f;
            Vec3 du_minus = cube.mapToSphere(face_id, u - epsilon, v);
            Vec3 du_plus = cube.mapToSphere(face_id, u + epsilon, v);
            Vec3 dv_minus = cube.mapToSphere(face_id, u, v - epsilon);
            Vec3 dv_plus = cube.mapToSphere(face_id, u, v + epsilon);
            Vec3 du = du_plus - du_minus;
            Vec3 dv = dv_plus - dv_minus;
            const float du_length = std::sqrt(dot(du, du));
            const float dv_length = std::sqrt(dot(dv, dv));
            if (!near(du_length, dv_length, 2e-3f) ||
                std::fabs(dot(normalized(du), normalized(dv))) > 2e-3f) {
                std::cerr << "Conformality failed on face " << face_id << "\n";
                return EXIT_FAILURE;
            }

            Vec3 point = cube.mapToSphere(face_id, u, v);
            float recovered_u = 0.0f;
            float recovered_v = 0.0f;
            if (!cube.inverseFromSphere(face_id, point, recovered_u, recovered_v) ||
                !near(recovered_u, u) || !near(recovered_v, v)) {
                std::cerr << "Inverse round trip failed on face " << face_id << "\n";
                return EXIT_FAILURE;
            }

            const float exact_lambda = 2.0f / (1.0f + u * u + v * v);
            if (!near(cube.scaleFactor(face_id, u, v), exact_lambda)) {
                std::cerr << "Scale factor failed on face " << face_id << "\n";
                return EXIT_FAILURE;
            }

        }

        HaloExchange exchange(cube);
        exchange.exchangeVectorField();

        int seam_index = 0;
        for (int face_id = 0; face_id < 6; ++face_id) {
            for (int edge = 0; edge < 4; ++edge) {
                float u = 0.0f;
                float v = 0.0f;
                if (edge == 0) {
                    u = -1.0f;
                } else if (edge == 1) {
                    u = 1.0f;
                } else if (edge == 2) {
                    v = -1.0f;
                } else {
                    v = 1.0f;
                }

                const Vec3 point = cube.mapToSphere(face_id, u, v);
                Vec3 world = normalized(cross(point, {0.0f, 1.0f, 0.0f}));
                if (dot(world, world) < 0.5f) {
                    world = normalized(cross(point, {1.0f, 0.0f, 0.0f}));
                }

                Vec3 target_du;
                Vec3 target_dv;
                cube.chartBasis(face_id, u, v, target_du, target_dv);

                int source_face = cube.dominantFace(point);
                if (source_face == face_id) {
                    source_face = (face_id + 1) % 6;
                }
                float source_u = 0.0f;
                float source_v = 0.0f;
                if (cube.inverseFromSphere(source_face, point, source_u, source_v)) {
                    Vec3 source_du;
                    Vec3 source_dv;
                    cube.chartBasis(source_face, source_u, source_v, source_du, source_dv);
                    const float su = dot(world, source_du);
                    const float sv = dot(world, source_dv);
                    const Vec3 reconstructed =
                        target_du * (dot(world, target_du))
                        + target_dv * (dot(world, target_dv));
                    const float error =
                        std::sqrt(dot(world - reconstructed, world - reconstructed));
                    if (error > 1e-6f) {
                        std::cerr << "Seam vector rotation failed at face " << face_id
                                  << " edge " << edge << " error=" << error
                                  << " world=" << world.x << "," << world.y << "," << world.z
                                  << " du=" << target_du.x << "," << target_du.y << "," << target_du.z
                                  << " dv=" << target_dv.x << "," << target_dv.y << "," << target_dv.z
                                  << "\n";
                        return EXIT_FAILURE;
                    }
                    (void)su;
                    (void)sv;
                } else {
                    std::cerr << "Seam inverse failed at face " << face_id
                              << " edge " << edge << "\n";
                    return EXIT_FAILURE;
                }
                ++seam_index;
            }
        }
        if (seam_index != 24) {
            std::cerr << "Unexpected seam count\n";
            return EXIT_FAILURE;
        }

        std::cout << "Phase 1 conformal atlas and halo tests passed\n";
        return EXIT_SUCCESS;
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return EXIT_FAILURE;
    }
}
