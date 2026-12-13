#include "vtr_exact/lookahead_format.hpp"

// Lookahead 二进制头的小端序列化、校验和与位移平面的行差分。

#include <stdexcept>

namespace vtr_exact {
namespace {

constexpr std::uint64_t kFnvOffset = 1469598103934665603ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

[[nodiscard]] std::uint64_t load_le64(const std::uint8_t* bytes) noexcept {
    std::uint64_t value = 0;
    for (unsigned byte = 0; byte < 8U; ++byte) {
        value |= static_cast<std::uint64_t>(bytes[byte]) << (byte * 8U);
    }
    return value;
}

[[nodiscard]] std::uint64_t mix_word(std::uint64_t hash,
                                     std::uint64_t word) noexcept {
    hash = (hash ^ word) * kFnvPrime;
    return hash ^ (hash >> 29U);
}

void check_plane_rows(std::span<std::uint16_t> values, std::size_t row_values,
                      std::size_t rows, std::size_t center_row,
                      std::size_t lag) {
    if (values.size() != row_values * rows || center_row >= rows || lag == 0) {
        throw std::invalid_argument("plane row delta layout is invalid");
    }
}

// row 行加上（add）或减去 reference 行，uint16 取模；循环可向量化。
void combine_rows(std::span<std::uint16_t> values, std::size_t row_values,
                  std::size_t row, std::size_t reference, bool add) {
    std::uint16_t* const target = &values[row * row_values];
    const std::uint16_t* const source = &values[reference * row_values];
    if (add) {
        for (std::size_t index = 0; index < row_values; ++index) {
            target[index] =
                static_cast<std::uint16_t>(target[index] + source[index]);
        }
    } else {
        for (std::size_t index = 0; index < row_values; ++index) {
            target[index] =
                static_cast<std::uint16_t>(target[index] - source[index]);
        }
    }
}

}  // namespace

std::uint64_t lookahead_checksum(std::span<const std::uint8_t> bytes) noexcept {
    // 四条独立链并行，主循环每次读 32 字节；尾部逐字节。启动时要对约 1 GB
    // 的 TI 载荷求和：与其他进程争用内存带宽时硬件预取跟不上，提前 2 KB
    // 软件预取（本机 3 个带宽陪跑下 0.58 → 0.24 s）。按整数相加，越过末尾
    // 也不构成越界指针。
    constexpr std::size_t kPrefetchBytes = 2048;
    std::uint64_t lanes[4] = {kFnvOffset, kFnvOffset ^ 1U, kFnvOffset ^ 2U,
                              kFnvOffset ^ 3U};
    const std::size_t blocks = bytes.size() / 32U * 32U;
    const auto start = reinterpret_cast<std::uintptr_t>(bytes.data());
    for (std::size_t offset = 0; offset < blocks; offset += 32U) {
        __builtin_prefetch(
            reinterpret_cast<const void*>(start + offset + kPrefetchBytes));
        for (std::size_t lane = 0; lane < 4U; ++lane) {
            lanes[lane] =
                mix_word(lanes[lane], load_le64(&bytes[offset + lane * 8U]));
        }
    }
    std::uint64_t hash = kFnvOffset;
    for (const std::uint64_t lane : lanes) {
        hash = mix_word(hash, lane);
    }
    for (std::size_t offset = blocks; offset < bytes.size(); ++offset) {
        hash = (hash ^ bytes[offset]) * kFnvPrime;
    }
    return mix_word(hash, bytes.size());
}

void encode_plane_rows(std::span<std::uint16_t> values, std::size_t row_values,
                       std::size_t rows, std::size_t center_row,
                       std::size_t lag) {
    check_plane_rows(values, row_values, rows, center_row, lag);
    // 参照行必须仍是原值：两侧都从最外行向中心处理。
    for (std::size_t row = 0; row + lag <= center_row; ++row) {
        combine_rows(values, row_values, row, row + lag, false);
    }
    for (std::size_t step = rows; step > center_row + lag; --step) {
        combine_rows(values, row_values, step - 1U, step - 1U - lag, false);
    }
}

void decode_plane_rows(std::span<std::uint16_t> values, std::size_t row_values,
                       std::size_t rows, std::size_t center_row,
                       std::size_t lag) {
    check_plane_rows(values, row_values, rows, center_row, lag);
    // 从中心向外：参照行已先解码。
    for (std::size_t step = center_row + 1U; step > lag; --step) {
        combine_rows(values, row_values, step - 1U - lag, step - 1U, true);
    }
    for (std::size_t row = center_row + lag; row < rows; ++row) {
        combine_rows(values, row_values, row, row - lag, true);
    }
}

void append_u16(std::vector<std::uint8_t>& output, std::uint16_t value) {
    output.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    output.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
}

void append_u32(std::vector<std::uint8_t>& output, std::uint32_t value) {
    for (unsigned shift = 0; shift < 32U; shift += 8U) {
        output.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
    }
}

void append_u64(std::vector<std::uint8_t>& output, std::uint64_t value) {
    for (unsigned shift = 0; shift < 64U; shift += 8U) {
        output.push_back(static_cast<std::uint8_t>((value >> shift) & 0xFFU));
    }
}

std::vector<std::uint8_t> serialize_lookahead_header(
    const LookaheadMetadata& metadata, std::uint32_t version) {
    if (version != kLookaheadVersion && version != kLookaheadSlimVersion) {
        throw std::invalid_argument("lookahead version is invalid");
    }
    std::vector<std::uint8_t> result;
    result.reserve(kLookaheadHeaderBytes);
    result.insert(result.end(), kLookaheadMagic.begin(), kLookaheadMagic.end());
    append_u32(result, version);
    append_u32(result, kLookaheadHeaderBytes);
    append_u32(result, metadata.grid_width);
    append_u32(result, metadata.grid_height);
    append_u32(result, metadata.port_count);
    append_u32(result, metadata.wire_count);
    append_u32(result, static_cast<std::uint32_t>(metadata.dx_min));
    append_u32(result, static_cast<std::uint32_t>(metadata.dx_max));
    append_u32(result, static_cast<std::uint32_t>(metadata.dy_min));
    append_u32(result, static_cast<std::uint32_t>(metadata.dy_max));
    append_u64(result, metadata.architecture_fingerprint);
    append_u64(result, metadata.payload_bytes);
    append_u64(result, metadata.payload_checksum);
    append_u32(result, metadata.short_class_count);
    append_u32(result, metadata.instance_count);
    while (result.size() < kLookaheadHeaderBytes) {
        result.push_back(0);
    }
    if (result.size() != kLookaheadHeaderBytes) {
        throw std::logic_error("lookahead header layout is invalid");
    }
    return result;
}

}  // namespace vtr_exact
