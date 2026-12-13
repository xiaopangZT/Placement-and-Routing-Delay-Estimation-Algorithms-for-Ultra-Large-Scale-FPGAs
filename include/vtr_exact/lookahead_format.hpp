#pragma once

// router_lookahead.bin 的二进制布局常量、元数据与序列化辅助函数。
// 文件 = 80 字节头 + uint16/int16 载荷（小端）。
// v5：wire 主序位移表（便于按源端口向量化合成平面）、嵌入可达 wire CSR、
// 短距离目标表、位置残差。
// v6：位移表按行差分存储（encode_plane_rows，zstd 压缩率提高约 10 倍），
// 校验和改为按 64 位字计算。
// v7（瘦身镜像，与 TI 表一起嵌入）：v6 去掉剖面模型的段——位移表与端口对 /
// 方向 / 距离校准表长度为 0，其余各段相同（vtr_exact_image_tool
// lookahead-slim 由 v6 镜像生成）。TI 表覆盖全部端口时剖面模型只剩少见的
// 回退行，改由 MapLookahead 按 From 的 Arc 出边展开到 TI 估计。

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <span>
#include <vector>

#include "vtr_exact/types.hpp"

namespace vtr_exact {

inline constexpr std::array<std::uint8_t, 8> kLookaheadMagic = {
    'V', 'T', 'R', 'L', 'K', 'A', '6', 0};
inline constexpr std::uint32_t kLookaheadVersion = 6;
inline constexpr std::uint32_t kLookaheadSlimVersion = 7;
inline constexpr std::uint32_t kLookaheadHeaderBytes = 80;
inline constexpr std::uint16_t kMissingLookahead = 0xFFFFU;  // 无剖面代价
inline constexpr std::size_t kCalibrationDirectionCount = 9;  // 0=同点 + 8 方向
inline constexpr std::size_t kCalibrationDistanceBucketCount = 11;
inline constexpr std::int16_t kMissingCalibration =
    std::numeric_limits<std::int16_t>::min();

inline constexpr int kShortLookaheadRadius = 7;
inline constexpr std::size_t kShortLookaheadWidth =
    static_cast<std::size_t>(2 * kShortLookaheadRadius + 1);
inline constexpr std::size_t kShortLookaheadPlane =
    kShortLookaheadWidth * kShortLookaheadWidth;

inline constexpr std::size_t kLocationEdgeBuckets = 5;
inline constexpr std::size_t kLocationBlockDistBuckets = 5;
inline constexpr std::size_t kLocationSideCount = 5;
inline constexpr std::size_t kLocationTableSize =
    kLocationEdgeBuckets * kLocationEdgeBuckets * kLocationBlockDistBuckets *
    kLocationBlockDistBuckets * kLocationSideCount * kLocationSideCount;
inline constexpr std::size_t kObstacleTableSize = 17;
inline constexpr std::size_t kShapeTableSize =
    kCalibrationDistanceBucketCount * kCalibrationDistanceBucketCount;
inline constexpr std::size_t kShapeModuloX = 10;
inline constexpr std::size_t kShapeModuloY = 12;
inline constexpr std::size_t kShapeModuloTableSize =
    kShapeModuloX * kShapeModuloY;
inline constexpr int kShapeModuloMinDistance = 32;
inline constexpr std::uint16_t kLocationNoBlock = 15;
inline constexpr std::uint32_t kSkipExtraKey =
    std::numeric_limits<std::uint32_t>::max();

struct LookaheadMetadata {
    std::uint32_t grid_width{};
    std::uint32_t grid_height{};
    std::uint32_t port_count{};
    std::uint32_t wire_count{};  // 等于 Net 模板数
    std::int32_t dx_min{};
    std::int32_t dx_max{};
    std::int32_t dy_min{};
    std::int32_t dy_max{};
    std::uint64_t architecture_fingerprint{};
    std::uint64_t payload_bytes{};
    std::uint64_t payload_checksum{};  // FNV-1a over payload
    std::uint32_t short_class_count{};
    std::uint32_t instance_count{};
};

// 四路 64 位字的 FNV 式散列：只用于发现镜像损坏，比逐字节 FNV-1a 快
// 一个数量级（嵌入镜像解压后有数百 MB）。
[[nodiscard]] std::uint64_t lookahead_checksum(
    std::span<const std::uint8_t> bytes) noexcept;

// 位移平面的行差分（uint16 取模，可逆）：平面共 rows 行、每行 row_values
// 个值，中心行 center_row 对应 dy = 0。与中心行相距 >= lag 的行存
// v[y] - v[y ∓ lag]（参照行更靠近中心）。代价随 |dy| 近似线性增长，差分后
// 的行在远处几乎是常数，zstd 压缩率大幅提高。解码可原地进行。
void encode_plane_rows(std::span<std::uint16_t> values, std::size_t row_values,
                       std::size_t rows, std::size_t center_row,
                       std::size_t lag);
void decode_plane_rows(std::span<std::uint16_t> values, std::size_t row_values,
                       std::size_t rows, std::size_t center_row,
                       std::size_t lag);
inline constexpr std::size_t kPlaneRowLag = 12;

void append_u16(std::vector<std::uint8_t>& output, std::uint16_t value);
void append_u32(std::vector<std::uint8_t>& output, std::uint32_t value);
void append_u64(std::vector<std::uint8_t>& output, std::uint64_t value);
// version 为 kLookaheadVersion 或 kLookaheadSlimVersion。
[[nodiscard]] std::vector<std::uint8_t> serialize_lookahead_header(
    const LookaheadMetadata& metadata,
    std::uint32_t version = kLookaheadVersion);

[[nodiscard]] inline std::size_t calibration_direction_index(int dx,
                                                             int dy) noexcept {
    // Rows: dx < 0, dx == 0, dx > 0; columns: dy < 0, dy == 0, dy > 0.
    constexpr std::uint8_t kTable[3][3] = {{6, 5, 4}, {7, 0, 3}, {8, 1, 2}};
    const int x = (dx > 0) - (dx < 0) + 1;
    const int y = (dy > 0) - (dy < 0) + 1;
    return kTable[x][y];
}

[[nodiscard]] inline std::size_t calibration_distance_bucket(
    int distance) noexcept {
    if (distance <= 0) {
        return 0;
    }
    const auto bits = static_cast<std::size_t>(
        std::bit_width(static_cast<unsigned>(distance)));
    return bits < kCalibrationDistanceBucketCount
               ? bits
               : kCalibrationDistanceBucketCount - 1U;
}

// 镜像中距离校准表的下标：同一端口对内按 [bucket][direction] 存放，
// 使同一距离段的 9 个方向共享一条缓存行（远距离查询集中在少数几段）。
// 离线拟合代码仍使用方向主序的 cell = direction * 11 + bucket。
[[nodiscard]] inline std::size_t distance_calibration_slot(
    std::size_t pair, std::size_t direction, std::size_t bucket) noexcept {
    return (pair * kCalibrationDistanceBucketCount + bucket) *
               kCalibrationDirectionCount +
           direction;
}

[[nodiscard]] inline std::size_t proximity_bucket(int distance) noexcept {
    if (distance <= 0) {
        return 0;
    }
    if (distance < 4) {
        return 1;
    }
    if (distance < 12) {
        return 2;
    }
    if (distance < 32) {
        return 3;
    }
    return 4;
}

[[nodiscard]] inline std::uint16_t pack_location_code(
    std::uint16_t edge, std::uint16_t dist, std::uint16_t side,
    std::uint16_t block) noexcept {
    return static_cast<std::uint16_t>((edge & 7U) | ((dist & 7U) << 3U) |
                                      ((side & 7U) << 6U) |
                                      ((block & 15U) << 9U));
}

[[nodiscard]] inline std::uint16_t location_edge(std::uint16_t code) noexcept {
    return static_cast<std::uint16_t>(code & 7U);
}

[[nodiscard]] inline std::uint16_t location_block_dist(
    std::uint16_t code) noexcept {
    return static_cast<std::uint16_t>((code >> 3U) & 7U);
}

[[nodiscard]] inline std::uint16_t location_side(std::uint16_t code) noexcept {
    return static_cast<std::uint16_t>((code >> 6U) & 7U);
}

[[nodiscard]] inline std::uint16_t location_block(std::uint16_t code) noexcept {
    return static_cast<std::uint16_t>((code >> 9U) & 15U);
}

[[nodiscard]] inline bool short_lookahead_range(std::int32_t dx,
                                                std::int32_t dy) noexcept {
    return dx >= -kShortLookaheadRadius && dx <= kShortLookaheadRadius &&
           dy >= -kShortLookaheadRadius && dy <= kShortLookaheadRadius;
}

[[nodiscard]] inline std::size_t short_lookahead_coordinate(
    std::int32_t dx, std::int32_t dy) noexcept {
    return static_cast<std::size_t>(dy + kShortLookaheadRadius) *
               kShortLookaheadWidth +
           static_cast<std::size_t>(dx + kShortLookaheadRadius);
}

inline constexpr std::uint16_t kLocationSideNone = 0;
inline constexpr std::uint16_t kLocationSideWest = 1;
inline constexpr std::uint16_t kLocationSideEast = 2;
inline constexpr std::uint16_t kLocationSideSouth = 3;
inline constexpr std::uint16_t kLocationSideNorth = 4;
inline constexpr std::uint16_t kBlockFlagHorizontal = 1;
inline constexpr std::uint16_t kBlockFlagVertical = 2;

[[nodiscard]] inline std::uint32_t location_calibration_key(
    std::uint16_t from_code, std::uint16_t to_code) noexcept {
    const std::uint16_t from_edge = location_edge(from_code);
    const std::uint16_t to_edge = location_edge(to_code);
    const std::uint16_t from_dist = location_block_dist(from_code);
    const std::uint16_t to_dist = location_block_dist(to_code);
    const std::uint16_t from_side = location_side(from_code);
    const std::uint16_t to_side = location_side(to_code);
    return static_cast<std::uint32_t>(
        ((((from_edge * kLocationEdgeBuckets + to_edge) *
               kLocationBlockDistBuckets +
           from_dist) *
              kLocationBlockDistBuckets +
          to_dist) *
             kLocationSideCount +
         from_side) *
            kLocationSideCount +
        to_side);
}

[[nodiscard]] inline std::uint32_t location_coarse_key(
    std::uint16_t from_code, std::uint16_t to_code) noexcept {
    const std::uint16_t from_edge = location_edge(from_code);
    const std::uint16_t to_edge = location_edge(to_code);
    const std::uint16_t from_side = location_side(from_code);
    const std::uint16_t to_side = location_side(to_code);
    return static_cast<std::uint32_t>(
        ((from_edge * kLocationEdgeBuckets + to_edge) * kLocationSideCount +
         from_side) *
            kLocationSideCount +
        to_side);
}

[[nodiscard]] inline std::uint32_t obstacle_calibration_key(
    std::uint16_t from_code, std::uint16_t to_code,
    std::span<const std::uint16_t> block_flags) noexcept {
    const std::uint16_t from_block = location_block(from_code);
    const std::uint16_t to_block = location_block(to_code);
    if (from_block == kLocationNoBlock || from_block != to_block ||
        from_block >= block_flags.size()) {
        return 0;
    }
    const std::uint16_t from_side = location_side(from_code);
    const std::uint16_t to_side = location_side(to_code);
    const bool opposite_h =
        (from_side == kLocationSideWest && to_side == kLocationSideEast) ||
        (from_side == kLocationSideEast && to_side == kLocationSideWest);
    const bool opposite_v =
        (from_side == kLocationSideSouth && to_side == kLocationSideNorth) ||
        (from_side == kLocationSideNorth && to_side == kLocationSideSouth);
    if (!opposite_h && !opposite_v) {
        return 0;
    }
    const std::uint16_t flags = block_flags[from_block];
    return 1U + static_cast<std::uint32_t>(opposite_h) +
           2U * static_cast<std::uint32_t>(opposite_v) +
           4U * static_cast<std::uint32_t>(flags & kBlockFlagHorizontal) +
           8U * static_cast<std::uint32_t>((flags >> 1U) & 1U);
}

[[nodiscard]] inline std::uint32_t shape_calibration_key(int dx,
                                                         int dy) noexcept {
    return static_cast<std::uint32_t>(
        calibration_distance_bucket(std::abs(dx)) *
            kCalibrationDistanceBucketCount +
        calibration_distance_bucket(std::abs(dy)));
}

[[nodiscard]] inline std::uint32_t shape_mod_calibration_key(int dx,
                                                             int dy) noexcept {
    const int span = std::max(std::abs(dx), std::abs(dy));
    if (span < kShapeModuloMinDistance) {
        return kSkipExtraKey;
    }
    return static_cast<std::uint32_t>(
        static_cast<unsigned>(std::abs(dx)) % kShapeModuloX +
        kShapeModuloX * (static_cast<unsigned>(std::abs(dy)) % kShapeModuloY));
}

}  // namespace vtr_exact
