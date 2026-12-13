#include "vtr_exact/ti_format.hpp"

// TI 表二进制头的小端序列化与解析。

#include <stdexcept>

#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/types.hpp"

namespace vtr_exact {
namespace {

[[nodiscard]] std::uint64_t read_le(std::span<const std::uint8_t> bytes,
                                    std::size_t offset, unsigned width) {
    if (offset + width > bytes.size()) {
        throw DataError("truncated TI table header");
    }
    std::uint64_t result = 0;
    for (unsigned byte = 0; byte < width; ++byte) {
        result |= static_cast<std::uint64_t>(bytes[offset + byte])
                  << (byte * 8U);
    }
    return result;
}

[[nodiscard]] std::uint32_t read_u32(std::span<const std::uint8_t> bytes,
                                     std::size_t offset) {
    return static_cast<std::uint32_t>(read_le(bytes, offset, 4U));
}

}  // namespace

std::vector<std::uint8_t> serialize_ti_header(const TiMetadata& metadata) {
    std::vector<std::uint8_t> result;
    result.reserve(kTiHeaderBytes);
    result.insert(result.end(), kTiMagic.begin(), kTiMagic.end());
    append_u32(result, kTiVersion);
    append_u32(result, kTiHeaderBytes);
    append_u32(result, metadata.grid_width);
    append_u32(result, metadata.grid_height);
    append_u32(result, metadata.port_count);
    append_u32(result, metadata.wire_count);
    append_u32(result, metadata.plane_count);
    append_u32(result, metadata.group_count);
    append_u32(result, metadata.lane_slots);
    append_u32(result, metadata.near_radius);
    append_u32(result, metadata.exact_x);
    append_u32(result, metadata.modulo_x);
    append_u32(result, metadata.exact_y);
    append_u32(result, metadata.modulo_y);
    append_u32(result, metadata.distance_bins);
    append_u32(result, metadata.cell_count);
    append_u32(result, metadata.block_count);
    append_u32(result, metadata.source_count);
    append_u64(result, metadata.architecture_fingerprint);
    append_u64(result, metadata.payload_bytes);
    append_u64(result, metadata.payload_checksum);
    append_u32(result, metadata.offset_count);
    append_u16(result, static_cast<std::uint16_t>(metadata.x_band_count));
    append_u16(result, static_cast<std::uint16_t>(metadata.y_band_count));
    for (const std::uint16_t band : metadata.x_bands) {
        append_u16(result, band);
    }
    for (const std::uint16_t band : metadata.y_bands) {
        append_u16(result, band);
    }
    while (result.size() < kTiHeaderBytes) {
        result.push_back(0);
    }
    if (result.size() != kTiHeaderBytes) {
        throw std::logic_error("TI table header layout is invalid");
    }
    return result;
}

TiMetadata parse_ti_header(std::span<const std::uint8_t> image) {
    if (image.size() < kTiHeaderBytes ||
        !std::equal(kTiMagic.begin(), kTiMagic.end(), image.begin())) {
        throw DataError("TI tables have an invalid magic value");
    }
    if (read_u32(image, 8) != kTiVersion ||
        read_u32(image, 12) != kTiHeaderBytes) {
        throw DataError("TI table format version is unsupported");
    }
    TiMetadata metadata;
    metadata.grid_width = read_u32(image, 16);
    metadata.grid_height = read_u32(image, 20);
    metadata.port_count = read_u32(image, 24);
    metadata.wire_count = read_u32(image, 28);
    metadata.plane_count = read_u32(image, 32);
    metadata.group_count = read_u32(image, 36);
    metadata.lane_slots = read_u32(image, 40);
    metadata.near_radius = read_u32(image, 44);
    metadata.exact_x = read_u32(image, 48);
    metadata.modulo_x = read_u32(image, 52);
    metadata.exact_y = read_u32(image, 56);
    metadata.modulo_y = read_u32(image, 60);
    metadata.distance_bins = read_u32(image, 64);
    metadata.cell_count = read_u32(image, 68);
    metadata.block_count = read_u32(image, 72);
    metadata.source_count = read_u32(image, 76);
    metadata.architecture_fingerprint = read_le(image, 80, 8U);
    metadata.payload_bytes = read_le(image, 88, 8U);
    metadata.payload_checksum = read_le(image, 96, 8U);
    metadata.offset_count = read_u32(image, 104);
    metadata.x_band_count = static_cast<std::uint32_t>(read_le(image, 108, 2U));
    metadata.y_band_count = static_cast<std::uint32_t>(read_le(image, 110, 2U));
    for (std::size_t band = 0; band < kTiMaxBands; ++band) {
        metadata.x_bands[band] =
            static_cast<std::uint16_t>(read_le(image, 112 + 2 * band, 2U));
        metadata.y_bands[band] =
            static_cast<std::uint16_t>(read_le(image, 120 + 2 * band, 2U));
    }
    return metadata;
}

}  // namespace vtr_exact
