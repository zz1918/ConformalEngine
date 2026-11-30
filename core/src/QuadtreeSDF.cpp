#include "codec/QuadtreeSDF.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <unordered_map>

static_assert(sizeof(CSDFHeader) == 32, "CSDFHeader must be 32 bytes");
static_assert(sizeof(CSDFTileEntry) == 12, "CSDFTileEntry must be 12 bytes");

uint32_t QuadtreeSDF::encodeMorton2D(uint32_t x, uint32_t y) {
    auto part1by1 = [](uint32_t n) -> uint32_t {
        n &= 0x0000ffffu;
        n = (n ^ (n << 8)) & 0x00ff00ffu;
        n = (n ^ (n << 4)) & 0x0f0f0f0fu;
        n = (n ^ (n << 2)) & 0x33333333u;
        n = (n ^ (n << 1)) & 0x55555555u;
        return n;
    };
    return (part1by1(y) << 1) | part1by1(x);
}

void QuadtreeSDF::decodeMorton2D(uint32_t code, uint32_t& x, uint32_t& y) {
    auto compact1by1 = [](uint32_t n) -> uint32_t {
        n &= 0x55555555u;
        n = (n ^ (n >> 1)) & 0x33333333u;
        n = (n ^ (n >> 2)) & 0x0f0f0f0fu;
        n = (n ^ (n >> 4)) & 0x00ff00ffu;
        n = (n ^ (n >> 8)) & 0x0000ffffu;
        return n;
    };
    x = compact1by1(code);
    y = compact1by1(code >> 1);
}

int16_t QuadtreeSDF::quantize(float meters) const {
    const float band = std::max(header_.sdf_band_meters, 1.0f);
    const float normalized_val = std::clamp(meters / band, -1.0f, 1.0f);
    return static_cast<int16_t>(std::lround(normalized_val * 32767.0f));
}

float QuadtreeSDF::dequantize(int16_t q) const {
    return (static_cast<float>(q) / 32767.0f) * header_.sdf_band_meters;
}

bool QuadtreeSDF::buildFromFunction(const ConformalCube& cube,
                                    const SDFFunction& sdf_fn,
                                    uint32_t max_depth,
                                    uint32_t tile_size,
                                    float sdf_band_meters) {
    if (tile_size < 2 || max_depth > 10 || sdf_band_meters <= 0.0f) {
        return false;
    }

    header_ = CSDFHeader{};
    header_.face_count = 6;
    header_.max_depth = max_depth;
    header_.tile_size = tile_size;
    header_.sdf_band_meters = sdf_band_meters;
    tiles_.clear();
    payload_.clear();

    const std::size_t tile_elems = static_cast<std::size_t>(tile_size) * tile_size;

    auto nodeIntersectsBand = [&](int face_id, uint32_t level, uint32_t tx, uint32_t ty) -> bool {
        const uint32_t grid = 1u << level;
        const float inv = 2.0f / static_cast<float>(grid);
        const float u0 = -1.0f + static_cast<float>(tx) * inv;
        const float v0 = -1.0f + static_cast<float>(ty) * inv;
        const int probes = 8;
        bool has_pos = false;
        bool has_neg = false;
        float min_abs = std::numeric_limits<float>::max();
        for (int py = 0; py < probes; ++py) {
            const float v = v0 + (static_cast<float>(py) / static_cast<float>(probes - 1)) * inv;
            for (int px = 0; px < probes; ++px) {
                const float u = u0 + (static_cast<float>(px) / static_cast<float>(probes - 1)) * inv;
                const float d = sdf_fn(cube.mapToSphere(face_id, u, v));
                min_abs = std::min(min_abs, std::fabs(d));
                if (d >= 0.0f) has_pos = true;
                if (d <= 0.0f) has_neg = true;
            }
        }
        return (has_pos && has_neg) || (min_abs <= sdf_band_meters * 1.15f);
    };

    auto traverse = [&](auto& self, int face_id, uint32_t level, uint32_t tx, uint32_t ty) -> void {
        if (!nodeIntersectsBand(face_id, level, tx, ty)) {
            return;
        }
        if (level < max_depth) {
            for (uint32_t dy = 0; dy < 2; ++dy) {
                for (uint32_t dx = 0; dx < 2; ++dx) {
                    self(self, face_id, level + 1, tx * 2 + dx, ty * 2 + dy);
                }
            }
            return;
        }

        CSDFTileEntry entry;
        entry.face_id = static_cast<uint8_t>(face_id);
        entry.quad_level = static_cast<uint8_t>(level);
        entry.morton_code = encodeMorton2D(tx, ty);
        entry.data_offset = static_cast<uint32_t>(payload_.size());
        tiles_.push_back(entry);

        const uint32_t grid = 1u << level;
        const float inv = 2.0f / static_cast<float>(grid);
        const float u0 = -1.0f + static_cast<float>(tx) * inv;
        const float v0 = -1.0f + static_cast<float>(ty) * inv;

        payload_.resize(payload_.size() + tile_elems);
        int16_t* dst = payload_.data() + entry.data_offset;

        for (uint32_t iy = 0; iy < tile_size; ++iy) {
            const float v = v0 + (static_cast<float>(iy) / static_cast<float>(tile_size - 1)) * inv;
            for (uint32_t ix = 0; ix < tile_size; ++ix) {
                const float u = u0 + (static_cast<float>(ix) / static_cast<float>(tile_size - 1)) * inv;
                const float d = sdf_fn(cube.mapToSphere(face_id, u, v));
                dst[iy * tile_size + ix] = quantize(d);
            }
        }
    };

    for (int face_id = 0; face_id < 6; ++face_id) {
        traverse(traverse, face_id, 0, 0, 0);
    }

    header_.total_leaf_tiles = static_cast<uint32_t>(tiles_.size());
    return true;
}

bool QuadtreeSDF::loadFromMemory(const uint8_t* data, std::size_t size) {
    if (!data || size < sizeof(CSDFHeader)) {
        return false;
    }

    CSDFHeader hdr{};
    std::memcpy(&hdr, data, sizeof(CSDFHeader));
    if (std::memcmp(hdr.magic, "CSDF", 4) != 0 || hdr.version != 1 || hdr.face_count != 6 || hdr.tile_size < 2) {
        return false;
    }

    const std::size_t dir_bytes = static_cast<std::size_t>(hdr.total_leaf_tiles) * sizeof(CSDFTileEntry);
    const std::size_t tile_elems = static_cast<std::size_t>(hdr.tile_size) * hdr.tile_size;
    const std::size_t payload_elems = static_cast<std::size_t>(hdr.total_leaf_tiles) * tile_elems;
    const std::size_t expected_bytes = sizeof(CSDFHeader) + dir_bytes + payload_elems * sizeof(int16_t);
    if (size < expected_bytes) {
        return false;
    }

    header_ = hdr;
    tiles_.resize(hdr.total_leaf_tiles);
    if (dir_bytes > 0) {
        std::memcpy(tiles_.data(), data + sizeof(CSDFHeader), dir_bytes);
    }

    payload_.resize(payload_elems);
    if (payload_elems > 0) {
        std::memcpy(payload_.data(), data + sizeof(CSDFHeader) + dir_bytes, payload_elems * sizeof(int16_t));
    }
    return true;
}

bool QuadtreeSDF::loadFromFile(const std::string& path) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) {
        return false;
    }
    const std::streamsize file_size = in.tellg();
    if (file_size <= 0) {
        return false;
    }
    in.seekg(0, std::ios::beg);
    std::vector<uint8_t> buffer(static_cast<std::size_t>(file_size));
    if (!in.read(reinterpret_cast<char*>(buffer.data()), file_size)) {
        return false;
    }
    return loadFromMemory(buffer.data(), buffer.size());
}

bool QuadtreeSDF::saveToFile(const std::string& path) const {
    std::ofstream out(path, std::ios::binary);
    if (!out) {
        return false;
    }
    out.write(reinterpret_cast<const char*>(&header_), sizeof(CSDFHeader));
    if (!tiles_.empty()) {
        out.write(reinterpret_cast<const char*>(tiles_.data()),
                  static_cast<std::streamsize>(tiles_.size() * sizeof(CSDFTileEntry)));
    }
    if (!payload_.empty()) {
        out.write(reinterpret_cast<const char*>(payload_.data()),
                  static_cast<std::streamsize>(payload_.size() * sizeof(int16_t)));
    }
    return out.good();
}

void QuadtreeSDF::decompressToCube(ConformalCube& cube) const {
    const uint32_t grid = 1u << header_.max_depth;
    std::vector<std::vector<int>> lookup(6, std::vector<int>(static_cast<std::size_t>(grid) * grid, -1));

    for (std::size_t idx = 0; idx < tiles_.size(); ++idx) {
        const CSDFTileEntry& t = tiles_[idx];
        if (t.face_id >= 6) continue;
        uint32_t tx = 0;
        uint32_t ty = 0;
        decodeMorton2D(t.morton_code, tx, ty);
        if (tx < grid && ty < grid) {
            lookup[t.face_id][static_cast<std::size_t>(ty) * grid + tx] = static_cast<int>(idx);
        }
    }

    const float tile_span = 2.0f / static_cast<float>(grid);
    const uint32_t ts = header_.tile_size;

    for (int face_id = 0; face_id < 6; ++face_id) {
        ChartFace& f = cube.face(face_id);
        for (int iv = 0; iv < f.stride; ++iv) {
            for (int iu = 0; iu < f.stride; ++iu) {
                const float u = std::clamp(
                    2.0f * static_cast<float>(iu - f.halo) / static_cast<float>(f.N - 1) - 1.0f,
                    -1.0f, 1.0f);
                const float v = std::clamp(
                    2.0f * static_cast<float>(iv - f.halo) / static_cast<float>(f.N - 1) - 1.0f,
                    -1.0f, 1.0f);

                const uint32_t tx = std::min(grid - 1, static_cast<uint32_t>((u + 1.0f) * 0.5f * grid));
                const uint32_t ty = std::min(grid - 1, static_cast<uint32_t>((v + 1.0f) * 0.5f * grid));
                const int tile_idx = lookup[face_id][static_cast<std::size_t>(ty) * grid + tx];

                const std::size_t cell = f.index(iu, iv);
                if (tile_idx < 0) {
                    f.sdf_coast[cell] = (f.topo_h[cell] >= 0.0f) ? header_.sdf_band_meters : -header_.sdf_band_meters;
                    continue;
                }

                const float u0 = -1.0f + static_cast<float>(tx) * tile_span;
                const float v0 = -1.0f + static_cast<float>(ty) * tile_span;
                const float fx = std::clamp((u - u0) / tile_span, 0.0f, 1.0f) * static_cast<float>(ts - 1);
                const float fy = std::clamp((v - v0) / tile_span, 0.0f, 1.0f) * static_cast<float>(ts - 1);
                const uint32_t x0 = std::min(ts - 1, static_cast<uint32_t>(std::floor(fx)));
                const uint32_t y0 = std::min(ts - 1, static_cast<uint32_t>(std::floor(fy)));
                const uint32_t x1 = std::min(ts - 1, x0 + 1);
                const uint32_t y1 = std::min(ts - 1, y0 + 1);
                const float ax = fx - static_cast<float>(x0);
                const float ay = fy - static_cast<float>(y0);

                const int16_t* src = payload_.data() + tiles_[tile_idx].data_offset;
                const float d00 = dequantize(src[y0 * ts + x0]);
                const float d10 = dequantize(src[y0 * ts + x1]);
                const float d01 = dequantize(src[y1 * ts + x0]);
                const float d11 = dequantize(src[y1 * ts + x1]);
                f.sdf_coast[cell] = (d00 * (1.0f - ax) + d10 * ax) * (1.0f - ay)
                                  + (d01 * (1.0f - ax) + d11 * ax) * ay;
            }
        }
    }
}

float QuadtreeSDF::sample(int face_id, float u, float v, float fallback_sign) const {
    if (face_id < 0 || face_id >= 6 || header_.tile_size < 2) {
        return fallback_sign * header_.sdf_band_meters;
    }
    const float uc = std::clamp(u, -1.0f, 1.0f);
    const float vc = std::clamp(v, -1.0f, 1.0f);
    const uint32_t grid = 1u << header_.max_depth;
    const uint32_t tx = std::min(grid - 1, static_cast<uint32_t>((uc + 1.0f) * 0.5f * grid));
    const uint32_t ty = std::min(grid - 1, static_cast<uint32_t>((vc + 1.0f) * 0.5f * grid));
    const uint32_t code = encodeMorton2D(tx, ty);

    for (const CSDFTileEntry& t : tiles_) {
        if (t.face_id == static_cast<uint8_t>(face_id) && t.morton_code == code) {
            const float tile_span = 2.0f / static_cast<float>(grid);
            const float u0 = -1.0f + static_cast<float>(tx) * tile_span;
            const float v0 = -1.0f + static_cast<float>(ty) * tile_span;
            const uint32_t ts = header_.tile_size;
            const float fx = std::clamp((uc - u0) / tile_span, 0.0f, 1.0f) * static_cast<float>(ts - 1);
            const float fy = std::clamp((vc - v0) / tile_span, 0.0f, 1.0f) * static_cast<float>(ts - 1);
            const uint32_t x0 = std::min(ts - 1, static_cast<uint32_t>(std::floor(fx)));
            const uint32_t y0 = std::min(ts - 1, static_cast<uint32_t>(std::floor(fy)));
            const uint32_t x1 = std::min(ts - 1, x0 + 1);
            const uint32_t y1 = std::min(ts - 1, y0 + 1);
            const float ax = fx - static_cast<float>(x0);
            const float ay = fy - static_cast<float>(y0);
            const int16_t* src = payload_.data() + t.data_offset;
            const float d00 = dequantize(src[y0 * ts + x0]);
            const float d10 = dequantize(src[y0 * ts + x1]);
            const float d01 = dequantize(src[y1 * ts + x0]);
            const float d11 = dequantize(src[y1 * ts + x1]);
            return (d00 * (1.0f - ax) + d10 * ax) * (1.0f - ay)
                 + (d01 * (1.0f - ax) + d11 * ax) * ay;
        }
    }
    return (fallback_sign >= 0.0f ? 1.0f : -1.0f) * header_.sdf_band_meters;
}

const CSDFHeader& QuadtreeSDF::header() const { return header_; }
const std::vector<CSDFTileEntry>& QuadtreeSDF::tiles() const { return tiles_; }

std::size_t QuadtreeSDF::encodedByteSize() const {
    return sizeof(CSDFHeader)
         + tiles_.size() * sizeof(CSDFTileEntry)
         + payload_.size() * sizeof(int16_t);
}
