#pragma once

#include "atlas/ConformalCube.hpp"

#include <functional>
#include <string>
#include <vector>

class SphericalHarm {
public:
    using HeightFunction = std::function<float(const Vec3& unit_point)>;

    SphericalHarm() = default;
    explicit SphericalHarm(int l_max);

    int lMax() const;
    std::size_t coefficientCount() const;
    const std::vector<double>& coefficients() const;
    void setCoefficients(int l_max, std::vector<double> coeffs);

    void projectFromFunction(const HeightFunction& fn, int l_max, int num_lat = 256, int num_lon = 512);

    float evaluate(const Vec3& unit_point) const;
    void reconstructToCube(ConformalCube& cube) const;

    std::string toJSON(int precision = 2) const;
    bool loadFromJSON(const std::string& json_text);
    bool loadFromFile(const std::string& path);
    bool saveToFile(const std::string& path, int precision = 2) const;

    static std::size_t coeffIndex(int l, int m);

private:
    int l_max_ = 0;
    std::vector<double> coeffs_;
};
