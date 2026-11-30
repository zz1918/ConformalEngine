#pragma once

#include "atlas/ConformalCube.hpp"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

struct CSDFHeader {
    char magic[4] = {'C', 'S', 'D', 'F'};
    uint32_t version = 1;
    uint32_t face_count = 6;
    uint32_t max_depth = 3;
    uint32_t tile_size = 32;
    uint32_t total_leaf_tiles = 0;
    float sdf_band_meters = 200000.0f;
    uint32_t reserved = 0;
};

struct CSDFTileEntry {
    uint8_t face_id = 0;
    uint8_t quad_level = 0;
    uint16_t reserved = 0;
    uint32_t morton_code = 0;
    uint32_t data_offset = 0;
};

class QuadtreeSDF {
public:
    using SDFFunction = std::function<float(const Vec3& unit_point)>;

    bool buildFromFunction(const ConformalCube& cube,
                           const SDFFunction& sdf_fn,
                           uint32_t max_depth = 3,
                           uint32_t tile_size = 32,
                           float sdf_band_meters = 200000.0f);

    bool loadFromMemory(const uint8_t* data, std::size_t size);
    bool loadFromFile(const std::string& path);
    bool saveToFile(const std::string& path) const;

    void decompressToCube(ConformalCube& cube) const;
    float sample(int face_id, float u, float v, float fallback_sign = -1.0f) const;

    const CSDFHeader& header() const;
    const std::vector<CSDFTileEntry>& tiles() const;
    std::size_t encodedByteSize() const;

    static uint32_t encodeMorton2D(uint32_t x, uint32_t y);
    static void decodeMorton2D(uint32_t code, uint32_t& x, uint32_t& y);

private:
    CSDFHeader header_{};
    std::vector<CSDFTileEntry> tiles_;
    std::vector<int16_t> payload_;

    int16_t quantize(float meters) const;
    float dequantize(int16_t q) const;
};
