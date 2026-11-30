#include "codec/SphericalHarm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace {
constexpr double kPi = 3.14159265358979323846;

void evaluateBasis(int l_max, double cos_theta, double phi, std::vector<double>& out_ylm) {
    const std::size_t count = static_cast<std::size_t>(l_max + 1) * (l_max + 1);
    out_ylm.assign(count, 0.0);

    const double x = std::clamp(cos_theta, -1.0, 1.0);
    const double sin_theta = std::sqrt(std::max(0.0, 1.0 - x * x));
    const double sqrt2 = std::sqrt(2.0);
    const double inv_sqrt4pi = 1.0 / std::sqrt(4.0 * kPi);

    std::vector<double> cos_m(static_cast<std::size_t>(l_max) + 1, 1.0);
    std::vector<double> sin_m(static_cast<std::size_t>(l_max) + 1, 0.0);
    if (l_max >= 1) {
        const double c1 = std::cos(phi);
        const double s1 = std::sin(phi);
        cos_m[1] = c1;
        sin_m[1] = s1;
        for (int m = 2; m <= l_max; ++m) {
            cos_m[m] = cos_m[m - 1] * c1 - sin_m[m - 1] * s1;
            sin_m[m] = sin_m[m - 1] * c1 + cos_m[m - 1] * s1;
        }
    }

    double p_mm = inv_sqrt4pi;
    for (int m = 0; m <= l_max; ++m) {
        if (m > 0) {
            p_mm *= -std::sqrt((2.0 * m + 1.0) / (2.0 * m)) * sin_theta;
        }

        if (m == 0) {
            out_ylm[SphericalHarm::coeffIndex(0, 0)] = p_mm;
        } else {
            out_ylm[SphericalHarm::coeffIndex(m, m)] = sqrt2 * p_mm * cos_m[m];
            out_ylm[SphericalHarm::coeffIndex(m, -m)] = sqrt2 * p_mm * sin_m[m];
        }

        if (m + 1 <= l_max) {
            double p_m1m = std::sqrt(2.0 * m + 3.0) * x * p_mm;
            if (m == 0) {
                out_ylm[SphericalHarm::coeffIndex(1, 0)] = p_m1m;
            } else {
                out_ylm[SphericalHarm::coeffIndex(m + 1, m)] = sqrt2 * p_m1m * cos_m[m];
                out_ylm[SphericalHarm::coeffIndex(m + 1, -m)] = sqrt2 * p_m1m * sin_m[m];
            }

            double p_prev2 = p_mm;
            double p_prev1 = p_m1m;
            for (int l = m + 2; l <= l_max; ++l) {
                const double ld = static_cast<double>(l);
                const double md = static_cast<double>(m);
                const double denom = ld * ld - md * md;
                const double a = std::sqrt((4.0 * ld * ld - 1.0) / denom);
                const double b = std::sqrt(((2.0 * ld + 1.0) * ((ld - 1.0) * (ld - 1.0) - md * md)) /
                                           ((2.0 * ld - 3.0) * denom));
                const double p_lm = a * x * p_prev1 - b * p_prev2;
                if (m == 0) {
                    out_ylm[SphericalHarm::coeffIndex(l, 0)] = p_lm;
                } else {
                    out_ylm[SphericalHarm::coeffIndex(l, m)] = sqrt2 * p_lm * cos_m[m];
                    out_ylm[SphericalHarm::coeffIndex(l, -m)] = sqrt2 * p_lm * sin_m[m];
                }
                p_prev2 = p_prev1;
                p_prev1 = p_lm;
            }
        }
    }
}
} // namespace

SphericalHarm::SphericalHarm(int l_max)
    : l_max_(std::max(0, l_max)),
      coeffs_(static_cast<std::size_t>(l_max_ + 1) * (l_max_ + 1), 0.0) {}

int SphericalHarm::lMax() const { return l_max_; }
std::size_t SphericalHarm::coefficientCount() const { return coeffs_.size(); }
const std::vector<double>& SphericalHarm::coefficients() const { return coeffs_; }

void SphericalHarm::setCoefficients(int l_max, std::vector<double> coeffs) {
    l_max_ = std::max(0, l_max);
    coeffs_ = std::move(coeffs);
    coeffs_.resize(static_cast<std::size_t>(l_max_ + 1) * (l_max_ + 1), 0.0);
}

std::size_t SphericalHarm::coeffIndex(int l, int m) {
    return static_cast<std::size_t>(l) * static_cast<std::size_t>(l + 1) + static_cast<std::size_t>(m);
}

void SphericalHarm::projectFromFunction(const HeightFunction& fn, int l_max, int num_lat, int num_lon) {
    l_max_ = std::max(0, l_max);
    const std::size_t count = static_cast<std::size_t>(l_max_ + 1) * (l_max_ + 1);
    coeffs_.assign(count, 0.0);

    const double d_theta = kPi / static_cast<double>(num_lat);
    const double d_phi = (2.0 * kPi) / static_cast<double>(num_lon);
    std::vector<double> ylm;

    for (int it = 0; it < num_lat; ++it) {
        const double theta = (static_cast<double>(it) + 0.5) * d_theta;
        const double sin_t = std::sin(theta);
        const double cos_t = std::cos(theta);
        const double weight = sin_t * d_theta * d_phi;

        for (int ip = 0; ip < num_lon; ++ip) {
            const double phi = (static_cast<double>(ip) + 0.5) * d_phi - kPi;
            const Vec3 p{
                static_cast<float>(sin_t * std::cos(phi)),
                static_cast<float>(cos_t),
                static_cast<float>(sin_t * std::sin(phi))
            };
            const double val = static_cast<double>(fn(p)) * weight;
            evaluateBasis(l_max_, cos_t, phi, ylm);
            for (std::size_t k = 0; k < count; ++k) {
                coeffs_[k] += val * ylm[k];
            }
        }
    }
}

float SphericalHarm::evaluate(const Vec3& unit_point) const {
    if (coeffs_.empty()) return 0.0f;
    const Vec3 p = normalized(unit_point);
    const double cos_theta = std::clamp(static_cast<double>(p.y), -1.0, 1.0);
    const double phi = std::atan2(static_cast<double>(p.z), static_cast<double>(p.x));

    std::vector<double> ylm;
    evaluateBasis(l_max_, cos_theta, phi, ylm);

    double sum = 0.0;
    const std::size_t count = std::min(coeffs_.size(), ylm.size());
    for (std::size_t k = 0; k < count; ++k) {
        sum += coeffs_[k] * ylm[k];
    }
    return static_cast<float>(sum);
}

void SphericalHarm::reconstructToCube(ConformalCube& cube) const {
    if (coeffs_.empty()) return;
    std::vector<double> ylm;
    for (int face_id = 0; face_id < 6; ++face_id) {
        ChartFace& f = cube.face(face_id);
        for (int iv = 0; iv < f.stride; ++iv) {
            for (int iu = 0; iu < f.stride; ++iu) {
                const float u = 2.0f * static_cast<float>(iu - f.halo) /
                                static_cast<float>(f.N - 1) - 1.0f;
                const float v = 2.0f * static_cast<float>(iv - f.halo) /
                                static_cast<float>(f.N - 1) - 1.0f;
                const Vec3 p = cube.mapToSphere(face_id, u, v);
                const double cos_theta = std::clamp(static_cast<double>(p.y), -1.0, 1.0);
                const double phi = std::atan2(static_cast<double>(p.z), static_cast<double>(p.x));
                evaluateBasis(l_max_, cos_theta, phi, ylm);
                double sum = 0.0;
                const std::size_t count = std::min(coeffs_.size(), ylm.size());
                for (std::size_t k = 0; k < count; ++k) {
                    sum += coeffs_[k] * ylm[k];
                }
                f.topo_h[f.index(iu, iv)] = static_cast<float>(sum);
            }
        }
    }
}

std::string SphericalHarm::toJSON(int precision) const {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(precision);
    oss << "{\"l_max\":" << l_max_ << ",\"coefficients\":[";
    for (std::size_t i = 0; i < coeffs_.size(); ++i) {
        if (i > 0) oss << ',';
        double val = coeffs_[i];
        if (std::fabs(val) < 1e-9) val = 0.0;
        oss << val;
    }
    oss << "]}";
    return oss.str();
}

bool SphericalHarm::loadFromJSON(const std::string& json_text) {
    const std::size_t lmax_pos = json_text.find("\"l_max\"");
    const std::size_t coeff_pos = json_text.find("\"coefficients\"");
    if (lmax_pos == std::string::npos || coeff_pos == std::string::npos) {
        return false;
    }

    const std::size_t colon_pos = json_text.find(':', lmax_pos);
    if (colon_pos == std::string::npos) return false;
    char* end_ptr = nullptr;
    const long parsed_lmax = std::strtol(json_text.c_str() + colon_pos + 1, &end_ptr, 10);
    if (parsed_lmax < 0 || parsed_lmax > 512) return false;

    const std::size_t arr_start = json_text.find('[', coeff_pos);
    const std::size_t arr_end = json_text.find(']', arr_start);
    if (arr_start == std::string::npos || arr_end == std::string::npos) return false;

    std::vector<double> parsed_coeffs;
    const std::size_t expected = static_cast<std::size_t>(parsed_lmax + 1) * (parsed_lmax + 1);
    parsed_coeffs.reserve(expected);

    const char* cur = json_text.c_str() + arr_start + 1;
    const char* stop = json_text.c_str() + arr_end;
    while (cur < stop) {
        while (cur < stop && (*cur == ' ' || *cur == '\n' || *cur == '\r' || *cur == '\t' || *cur == ',')) {
            ++cur;
        }
        if (cur >= stop) break;
        char* next = nullptr;
        const double val = std::strtod(cur, &next);
        if (next == cur) return false;
        parsed_coeffs.push_back(val);
        cur = next;
    }

    if (parsed_coeffs.size() != expected) {
        return false;
    }
    l_max_ = static_cast<int>(parsed_lmax);
    coeffs_ = std::move(parsed_coeffs);
    return true;
}

bool SphericalHarm::loadFromFile(const std::string& path) {
    std::ifstream in(path);
    if (!in) return false;
    std::ostringstream oss;
    oss << in.rdbuf();
    return loadFromJSON(oss.str());
}

bool SphericalHarm::saveToFile(const std::string& path, int precision) const {
    std::ofstream out(path, std::ios::binary);
    if (!out) return false;
    const std::string json = toJSON(precision);
    out.write(json.data(), static_cast<std::streamsize>(json.size()));
    return out.good();
}
