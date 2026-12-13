#include "vtr_exact/architecture_format.hpp"

// 架构二进制头的小端序列化与 FNV-1a 校验和。

#include <algorithm>
#include <bit>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "vtr_exact/types.hpp"

namespace vtr_exact {
namespace {

void require_available(std::span<const std::uint8_t> bytes, std::size_t offset,
                       std::size_t count) {
    if (offset > bytes.size() || count > bytes.size() - offset) {
        throw DataError("truncated architecture payload");
    }
}

[[nodiscard]] std::uint16_t read_u16_at(std::span<const std::uint8_t> bytes,
                                        std::size_t offset) {
    require_available(bytes, offset, 2);
    return static_cast<std::uint16_t>(bytes[offset]) |
           static_cast<std::uint16_t>(
               static_cast<std::uint16_t>(bytes[offset + 1U]) << 8U);
}

[[nodiscard]] std::uint32_t read_u32_at(std::span<const std::uint8_t> bytes,
                                        std::size_t offset) {
    require_available(bytes, offset, 4);
    return static_cast<std::uint32_t>(bytes[offset]) |
           (static_cast<std::uint32_t>(bytes[offset + 1U]) << 8U) |
           (static_cast<std::uint32_t>(bytes[offset + 2U]) << 16U) |
           (static_cast<std::uint32_t>(bytes[offset + 3U]) << 24U);
}

[[nodiscard]] std::uint64_t read_u64_at(std::span<const std::uint8_t> bytes,
                                        std::size_t offset) {
    require_available(bytes, offset, 8);
    std::uint64_t value = 0;
    for (unsigned byte = 0; byte < 8U; ++byte) {
        value |= static_cast<std::uint64_t>(bytes[offset + byte])
                 << (byte * 8U);
    }
    return value;
}

void copy_u16_array(std::span<const std::uint8_t> bytes, std::size_t offset,
                    std::vector<std::uint16_t>& output, std::size_t count) {
    require_available(bytes, offset, count * sizeof(std::uint16_t));
    output.resize(count);
    if constexpr (std::endian::native == std::endian::little) {
        std::memcpy(output.data(), bytes.data() + offset,
                    count * sizeof(std::uint16_t));
        return;
    }
    for (std::size_t index = 0; index < count; ++index) {
        output[index] =
            read_u16_at(bytes, offset + index * sizeof(std::uint16_t));
    }
}

void copy_u32_array(std::span<const std::uint8_t> bytes, std::size_t offset,
                    std::vector<std::uint32_t>& output, std::size_t count) {
    require_available(bytes, offset, count * sizeof(std::uint32_t));
    output.resize(count);
    if constexpr (std::endian::native == std::endian::little) {
        std::memcpy(output.data(), bytes.data() + offset,
                    count * sizeof(std::uint32_t));
        return;
    }
    for (std::size_t index = 0; index < count; ++index) {
        output[index] =
            read_u32_at(bytes, offset + index * sizeof(std::uint32_t));
    }
}

}  // namespace

std::uint64_t architecture_checksum(
    std::span<const std::uint8_t> bytes) noexcept {
    std::uint64_t hash = 1469598103934665603ULL;
    for (const std::uint8_t byte : bytes) {
        hash ^= byte;
        hash *= 1099511628211ULL;
    }
    return hash;
}

void append_architecture_u8(std::vector<std::uint8_t>& output,
                            std::uint8_t value) {
    output.push_back(value);
}

void append_architecture_u16(std::vector<std::uint8_t>& output,
                             std::uint16_t value) {
    output.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    output.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
}

void append_architecture_u32(std::vector<std::uint8_t>& output,
                             std::uint32_t value) {
    for (unsigned shift = 0; shift < 32U; shift += 8U) {
        output.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
    }
}

void append_architecture_u64(std::vector<std::uint8_t>& output,
                             std::uint64_t value) {
    for (unsigned shift = 0; shift < 64U; shift += 8U) {
        output.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
    }
}

void append_architecture_i16(std::vector<std::uint8_t>& output,
                             std::int16_t value) {
    append_architecture_u16(output, std::bit_cast<std::uint16_t>(value));
}

void append_architecture_u16_array(std::vector<std::uint8_t>& output,
                                   std::span<const std::uint16_t> values) {
    const std::size_t bytes = values.size() * sizeof(std::uint16_t);
    const std::size_t start = output.size();
    output.resize(start + bytes);
    if constexpr (std::endian::native == std::endian::little) {
        if (!values.empty()) {
            std::memcpy(output.data() + start, values.data(), bytes);
        }
        return;
    }
    output.resize(start);
    for (const std::uint16_t value : values) {
        append_architecture_u16(output, value);
    }
}

void append_architecture_u32_array(std::vector<std::uint8_t>& output,
                                   std::span<const std::uint32_t> values) {
    const std::size_t bytes = values.size() * sizeof(std::uint32_t);
    const std::size_t start = output.size();
    output.resize(start + bytes);
    if constexpr (std::endian::native == std::endian::little) {
        if (!values.empty()) {
            std::memcpy(output.data() + start, values.data(), bytes);
        }
        return;
    }
    output.resize(start);
    for (const std::uint32_t value : values) {
        append_architecture_u32(output, value);
    }
}

void append_architecture_string16(std::vector<std::uint8_t>& output,
                                  std::string_view text) {
    if (text.size() > std::numeric_limits<std::uint16_t>::max()) {
        throw DataError("architecture string exceeds 16-bit length");
    }
    append_architecture_u16(output, static_cast<std::uint16_t>(text.size()));
    output.insert(output.end(), text.begin(), text.end());
}

std::vector<std::uint8_t> serialize_architecture_header(
    const ArchitectureMetadata& metadata) {
    std::vector<std::uint8_t> result;
    result.reserve(kArchitectureHeaderBytes);
    result.insert(result.end(), kArchitectureMagic.begin(),
                  kArchitectureMagic.end());
    append_architecture_u32(result, kArchitectureVersion);
    append_architecture_u32(result, kArchitectureHeaderBytes);
    append_architecture_u32(result, metadata.grid_width);
    append_architecture_u32(result, metadata.grid_height);
    append_architecture_u32(result, metadata.port_count);
    append_architecture_u32(result, metadata.instance_count);
    append_architecture_u32(result, metadata.arc_count);
    append_architecture_u32(result, metadata.net_count);
    append_architecture_u32(result, metadata.valid_net_count);
    append_architecture_u32(result, 0);
    append_architecture_u64(result, metadata.architecture_fingerprint);
    append_architecture_u64(result, metadata.payload_bytes);
    append_architecture_u64(result, metadata.payload_checksum);
    while (result.size() < kArchitectureHeaderBytes) {
        result.push_back(0);
    }
    if (result.size() != kArchitectureHeaderBytes) {
        throw std::logic_error("architecture header layout is invalid");
    }
    return result;
}

ArchitectureMetadata parse_architecture_header(
    std::span<const std::uint8_t> image) {
    if (image.size() < kArchitectureHeaderBytes ||
        !std::equal(kArchitectureMagic.begin(), kArchitectureMagic.end(),
                    image.begin())) {
        throw DataError("embedded architecture has an invalid magic value");
    }
    const std::uint32_t version = read_u32_at(image, 8);
    const std::uint32_t header_bytes = read_u32_at(image, 12);
    if (version != kArchitectureVersion ||
        header_bytes != kArchitectureHeaderBytes) {
        throw DataError("embedded architecture format version is unsupported");
    }
    ArchitectureMetadata metadata;
    metadata.grid_width = read_u32_at(image, 16);
    metadata.grid_height = read_u32_at(image, 20);
    metadata.port_count = read_u32_at(image, 24);
    metadata.instance_count = read_u32_at(image, 28);
    metadata.arc_count = read_u32_at(image, 32);
    metadata.net_count = read_u32_at(image, 36);
    metadata.valid_net_count = read_u32_at(image, 40);
    metadata.architecture_fingerprint = read_u64_at(image, 48);
    metadata.payload_bytes = read_u64_at(image, 56);
    metadata.payload_checksum = read_u64_at(image, 64);
    return metadata;
}

ArchitecturePayloadReader::ArchitecturePayloadReader(
    std::span<const std::uint8_t> payload)
    : payload_(payload) {}

void ArchitecturePayloadReader::require(std::size_t bytes) const {
    require_available(payload_, offset_, bytes);
}

std::uint8_t ArchitecturePayloadReader::u8() {
    require(1);
    return payload_[offset_++];
}

std::uint16_t ArchitecturePayloadReader::u16() {
    const std::uint16_t value = read_u16_at(payload_, offset_);
    offset_ += 2;
    return value;
}

std::uint32_t ArchitecturePayloadReader::u32() {
    const std::uint32_t value = read_u32_at(payload_, offset_);
    offset_ += 4;
    return value;
}

std::int16_t ArchitecturePayloadReader::i16() {
    return std::bit_cast<std::int16_t>(u16());
}

std::string ArchitecturePayloadReader::string16() {
    const std::uint16_t length = u16();
    require(length);
    std::string text(reinterpret_cast<const char*>(payload_.data() + offset_),
                     length);
    offset_ += length;
    return text;
}

void ArchitecturePayloadReader::u16_array(std::vector<std::uint16_t>& output,
                                          std::size_t count) {
    copy_u16_array(payload_, offset_, output, count);
    offset_ += count * sizeof(std::uint16_t);
}

void ArchitecturePayloadReader::u32_array(std::vector<std::uint32_t>& output,
                                          std::size_t count) {
    copy_u32_array(payload_, offset_, output, count);
    offset_ += count * sizeof(std::uint32_t);
}

void ArchitecturePayloadReader::expect_consumed() const {
    if (offset_ != payload_.size()) {
        throw DataError("architecture payload has trailing bytes");
    }
}

}  // namespace vtr_exact
