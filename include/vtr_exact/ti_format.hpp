#pragma once

// ti_tables.bin：平移不变（translation-invariant，TI）精确前瞻表的布局。
// 文件 = 128 字节头 + 小端载荷。
//
// T(from 端口, to 端口, dx, dy) 是虚拟网格（(2W-1) x (2H-1)，源点居中，
// 没有 Gap Line、Gap Block 与网格边界）上的精确最短延时：
//   T = min_{w ∈ Arr(to)} d(w, D) + arrival[to][w]
// d(w, D) 为从 From 端口出发、经线 w 到达其末端 I_w 的精确代价；Arr(to)
// 为经同一 SRB 的 Arc 能到达 To 端口的线。线按 lane（到达端口名方括号内
// 的编号）分 8 组，每组占 24 个槽位（slot = lane * 24 + 组内序号）。
//
// 运行期（W 模型）：
//   近场（|dx|、|dy| <= near_radius）：near[from][D][slot] 直接存 d(w, D)，
//     对任何 To 端口都精确；
//   远场：d(w, D) ≈ plane[from][D][lane(w)] + offset[from][cell(D)][slot]，
//     plane 为该 lane 内各线的最小值，offset 为线 w 在单元内相对它的加权
//     中位数偏移（uint8，截断到 255）。
// 每个 To 端口的到达线最多落在 2 个 lane 上，查询只读这 2 个 lane 的
// 24 个槽位（SSE2 两路饱和加法 + 最小值）。
//
// 远场单元（cell）：象限 × x 码 × y 码 × 距离段，再压成稠密编号：
//   x 码 = |dx| < exact_x ? |dx|
//                         : exact_x + 带号 × modulo_x + |dx| mod modulo_x，
//   带号 = x_bands 中不超过 |dx| 的分界数（y 同理）；
//   距离段按 Chebyshev 距离查 distance_bin 表。
// 只有虚拟平面上实际出现的远场单元才分配编号（ti_cell_map）。
//
// v4：在 v3 上给 x、y 码加带（头里各至多 kTiMaxBands 个分界）：取模的
// 余数相同、距离不同的位移不再共用单元，偏移随距离的漂移按带拟合。
//
// v3：平面表（平面 + 近场）与偏移表分开编号，每个 From 端口（source）
// 各指一张平面表与一张偏移表，并各带 lane 轮换 r：source 在 (lane l, 第 k
// 条) 的线读表中 ((l - r) mod 8, 第 k 条) 的数据。
//   自有：平面表与偏移表都是自己的，轮换为 0；
//   混合：公开答案之外的同类端口，平面与近场是自己的（精确），远场偏移
//     借用同类端口的偏移表并轮换（构建时按自己的平面挑选来源与轮换）；
//   别名：平面与偏移都借用同类端口的表，两个轮换相同（v2 的别名）。
// 平面表与偏移表都可以存成相对另一张表（残差基表，自身不能再有基表）的
// 残差：A/B 双胞胎 S 线（同一 Net 位移、同一到达 lane）的表几乎相同。
//
// 载荷（按顺序，uint16 除非注明；各大段起点按 64 字节对齐）：
//   sources[source][5]（端口、平面表、平面轮换、偏移表、偏移轮换） |
//   plane_tables[plane][3]（属主端口、残差基表或 kTiNoBase、基表轮换） |
//   offset_tables[offset][3]（同上） |
//   wire_slot[wire] | distance_bin[max(W,H)] |
//   blocks[block][8] | arrivals[port][slot] |
//   near[plane] | planes[plane]（[VH][VW][lane] 逐表行差分） |
//   offsets[offset][slot][cell]（uint8）
//
// 为了压缩，近场、平面与偏移在镜像里都做了可逆变换，加载时还原：
//   near[plane]：每个槽位的 d(w, D) 减去同一位移上它所在 lane 的平面值
//     （缺失为 0xFFFF），[slot][cell] 排列，低字节全部在前、高字节在后；
//     加载后为 [cell][slot] 的绝对值。
//   planes[plane]：行差分后的 uint16 拆成低字节段与高字节段；有基表时存
//     本表减去按轮换重排 lane 的基表（行差分域，模 65536；行差分是线性的）。
//   offsets[offset][slot]：无基表时先减去 y 码小 1 的单元，再减去距离段
//     小 1 的单元（ti_offset_predictors，模 256）；有基表时存本表减去基表
//     轮换后槽位的绝对值（模 256，不再做单元差分）。加载后转置为
//     [cell][slot]，每个单元一条 192 字节记录。

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <span>
#include <vector>

namespace vtr_exact {

inline constexpr std::array<std::uint8_t, 8> kTiMagic = {'V', 'T', 'R', 'T',
                                                         'I', 'N', 'V', 0};
inline constexpr std::uint32_t kTiVersion = 4;
inline constexpr std::uint32_t kTiHeaderBytes = 128;
inline constexpr std::size_t kTiGroupCount = 8;  // lane 数：平面记录 16 字节
inline constexpr std::size_t kTiLaneSlots = 24;  // 每个 lane 的槽位（补齐）
inline constexpr std::size_t kTiSlots = kTiGroupCount * kTiLaneSlots;
inline constexpr int kTiNearRadius = 7;
inline constexpr std::size_t kTiNearWidth =
    static_cast<std::size_t>(2 * kTiNearRadius + 1);
inline constexpr std::size_t kTiNearCells = kTiNearWidth * kTiNearWidth;
inline constexpr std::uint16_t kTiMissing = 0xFFFFU;
inline constexpr std::uint16_t kTiNoCell = 0xFFFFU;
inline constexpr std::size_t kTiBlockFields = 8;
inline constexpr std::size_t kTiSourceFields = 5;
inline constexpr std::size_t kTiTableFields = 3;
inline constexpr std::uint16_t kTiNoBase = 0xFFFFU;
inline constexpr std::size_t kTiAlignment = 64;
inline constexpr std::size_t kTiQuadrants = 4;
inline constexpr std::uint16_t kTiBlockHorizontal = 1;
inline constexpr std::uint16_t kTiBlockVertical = 2;
inline constexpr std::size_t kTiMaxBands = 4;  // 每个轴的带分界数上限

struct TiMetadata {
    std::uint32_t grid_width{};
    std::uint32_t grid_height{};
    std::uint32_t port_count{};
    std::uint32_t wire_count{};
    std::uint32_t plane_count{};  // 平面表（含近场）数
    std::uint32_t group_count{};
    std::uint32_t lane_slots{};
    std::uint32_t near_radius{};
    std::uint32_t exact_x{};  // |dx| < exact_x 各自成单元
    std::uint32_t modulo_x{};
    std::uint32_t exact_y{};
    std::uint32_t modulo_y{};
    std::uint32_t distance_bins{};
    std::uint32_t cell_count{};  // 每个 From 端口的稠密远场单元数
    std::uint32_t block_count{};
    std::uint32_t source_count{};  // From 端口数
    std::uint64_t architecture_fingerprint{};
    std::uint64_t payload_bytes{};
    std::uint64_t payload_checksum{};  // lookahead_checksum(payload)
    std::uint32_t offset_count{};      // 偏移表数
    // 带分界（递增，都大于 exact 且小于网格边长；未用的为 0）。
    std::uint32_t x_band_count{};
    std::array<std::uint16_t, kTiMaxBands> x_bands{};
    std::uint32_t y_band_count{};
    std::array<std::uint16_t, kTiMaxBands> y_bands{};
};

// 载荷内各段的字节偏移（相对载荷起点）与总长；构建与加载共用。
struct TiLayout {
    std::size_t plane_width{};
    std::size_t plane_height{};
    std::size_t plane_values{};  // 每张平面表：VH * VW * lane
    std::size_t near_values{};   // 每张平面表：near_cells * slot
    std::size_t offset_bytes{};  // 每张偏移表：cell_count * slot
    std::size_t sources{};
    std::size_t plane_tables{};
    std::size_t offset_tables{};
    std::size_t wire_slot{};
    std::size_t distance_bin{};
    std::size_t blocks{};
    std::size_t arrivals{};
    std::size_t near{};
    std::size_t planes{};
    std::size_t offsets{};
    std::size_t total{};
};

[[nodiscard]] inline std::size_t ti_distance_span(
    const TiMetadata& metadata) noexcept {
    return std::max(metadata.grid_width, metadata.grid_height);
}

[[nodiscard]] inline std::size_t ti_x_values(
    const TiMetadata& metadata) noexcept {
    return std::size_t{metadata.exact_x} +
           (std::size_t{metadata.x_band_count} + 1U) * metadata.modulo_x;
}

[[nodiscard]] inline std::size_t ti_y_values(
    const TiMetadata& metadata) noexcept {
    return std::size_t{metadata.exact_y} +
           (std::size_t{metadata.y_band_count} + 1U) * metadata.modulo_y;
}

// 一个轴的单元码（见文件头）：exact 以下精确，以上为带号 × 模 + 余数。
[[nodiscard]] inline std::size_t ti_axis_code(
    std::size_t distance, std::uint32_t exact, std::uint32_t modulo,
    std::span<const std::uint16_t> bands) noexcept {
    if (distance < exact) {
        return distance;
    }
    std::size_t band = 0;
    while (band < bands.size() && distance >= bands[band]) {
        ++band;
    }
    return exact + band * modulo + distance % modulo;
}

[[nodiscard]] inline std::size_t ti_x_code(const TiMetadata& metadata,
                                           std::size_t distance) noexcept {
    return ti_axis_code(
        distance, metadata.exact_x, metadata.modulo_x,
        std::span(metadata.x_bands.data(),
                  std::min<std::size_t>(metadata.x_band_count, kTiMaxBands)));
}

[[nodiscard]] inline std::size_t ti_y_code(const TiMetadata& metadata,
                                           std::size_t distance) noexcept {
    return ti_axis_code(
        distance, metadata.exact_y, metadata.modulo_y,
        std::span(metadata.y_bands.data(),
                  std::min<std::size_t>(metadata.y_band_count, kTiMaxBands)));
}

// 单元划分参数合法：模不为 0，exact 与模不超过网格边长，带分界递增、都在
// (exact, 边长) 内，未用的分界为 0（头是规范的）。
[[nodiscard]] inline bool ti_axes_valid(const TiMetadata& metadata) noexcept {
    const auto axis = [](std::uint32_t exact, std::uint32_t modulo,
                         std::uint32_t count,
                         const std::array<std::uint16_t, kTiMaxBands>& bands,
                         std::uint32_t size) {
        if (exact > size || modulo == 0U || modulo > size ||
            count > kTiMaxBands) {
            return false;
        }
        std::uint32_t previous = exact;
        for (std::size_t band = 0; band < kTiMaxBands; ++band) {
            if (band >= count) {
                if (bands[band] != 0U) {
                    return false;
                }
                continue;
            }
            if (bands[band] <= previous || bands[band] >= size) {
                return false;
            }
            previous = bands[band];
        }
        return true;
    };
    return axis(metadata.exact_x, metadata.modulo_x, metadata.x_band_count,
                metadata.x_bands, metadata.grid_width) &&
           axis(metadata.exact_y, metadata.modulo_y, metadata.y_band_count,
                metadata.y_bands, metadata.grid_height);
}

// 稠密化之前的单元总数（含从未出现的组合）。
[[nodiscard]] inline std::size_t ti_raw_cells(
    const TiMetadata& metadata) noexcept {
    return kTiQuadrants * ti_x_values(metadata) * ti_y_values(metadata) *
           metadata.distance_bins;
}

[[nodiscard]] inline TiLayout ti_layout(const TiMetadata& metadata) noexcept {
    TiLayout layout;
    layout.plane_width = std::size_t{metadata.grid_width} * 2U - 1U;
    layout.plane_height = std::size_t{metadata.grid_height} * 2U - 1U;
    layout.plane_values =
        layout.plane_width * layout.plane_height * metadata.group_count;
    const std::size_t slots =
        std::size_t{metadata.group_count} * metadata.lane_slots;
    const std::size_t near_width = std::size_t{metadata.near_radius} * 2U + 1U;
    layout.near_values = near_width * near_width * slots;
    layout.offset_bytes = std::size_t{metadata.cell_count} * slots;
    std::size_t offset = 0;
    const auto take = [&offset](std::size_t bytes) {
        const std::size_t start = offset;
        offset += bytes;
        return start;
    };
    // 段起点（含文件头）按缓存行对齐：平面记录与偏移记录不会无谓跨行。
    const auto align = [&offset] {
        const std::size_t absolute = kTiHeaderBytes + offset;
        offset += (kTiAlignment - absolute % kTiAlignment) % kTiAlignment;
    };
    constexpr std::size_t kU16 = sizeof(std::uint16_t);
    layout.sources =
        take(std::size_t{metadata.source_count} * kTiSourceFields * kU16);
    layout.plane_tables =
        take(std::size_t{metadata.plane_count} * kTiTableFields * kU16);
    layout.offset_tables =
        take(std::size_t{metadata.offset_count} * kTiTableFields * kU16);
    layout.wire_slot = take(std::size_t{metadata.wire_count} * kU16);
    layout.distance_bin = take(ti_distance_span(metadata) * kU16);
    layout.blocks =
        take(std::size_t{metadata.block_count} * kTiBlockFields * kU16);
    align();
    layout.arrivals = take(std::size_t{metadata.port_count} * slots * kU16);
    align();
    layout.near =
        take(std::size_t{metadata.plane_count} * layout.near_values * kU16);
    align();
    layout.planes =
        take(std::size_t{metadata.plane_count} * layout.plane_values * kU16);
    align();
    layout.offsets =
        take(std::size_t{metadata.offset_count} * layout.offset_bytes);
    align();
    layout.total = offset;
    return layout;
}

// lane 轮换：轮换 r 的 source 在 lane l 上读表的 lane (l - r) mod 8，槽位
// (lane l, 第 k 条) 读 ((l - r) mod 8, 第 k 条)。
[[nodiscard]] inline std::size_t ti_rotated_lane(std::size_t lane,
                                                 unsigned rotation) noexcept {
    return (lane + kTiGroupCount - rotation % kTiGroupCount) % kTiGroupCount;
}

[[nodiscard]] inline std::size_t ti_rotated_slot(std::size_t slot,
                                                 unsigned rotation) noexcept {
    return ti_rotated_lane(slot / kTiLaneSlots, rotation) * kTiLaneSlots +
           slot % kTiLaneSlots;
}

// 平面表在镜像中的字节拆分：values.size() 个 uint16 的低字节全部在前、
// 高字节在后（bytes 长 2 * values.size()）。
inline void ti_split_plane_bytes(std::span<const std::uint16_t> values,
                                 std::uint8_t* bytes) noexcept {
    const std::size_t count = values.size();
    for (std::size_t index = 0; index < count; ++index) {
        bytes[index] = static_cast<std::uint8_t>(values[index] & 0xFFU);
        bytes[count + index] = static_cast<std::uint8_t>(values[index] >> 8U);
    }
}

inline void ti_merge_plane_bytes(const std::uint8_t* bytes,
                                 std::span<std::uint16_t> values) noexcept {
    const std::size_t count = values.size();
    for (std::size_t index = 0; index < count; ++index) {
        values[index] = static_cast<std::uint16_t>(
            bytes[index] | (std::uint32_t{bytes[count + index]} << 8U));
    }
}

// 平面残差（行差分域，[D][lane] 交错）：values[D][l] 加上（add 为假时
// 减去）base[D][(l - r) mod 8]，模 65536。
inline void ti_apply_plane_base(std::span<std::uint16_t> values,
                                std::span<const std::uint16_t> base,
                                unsigned rotation, bool add) noexcept {
    std::array<std::size_t, kTiGroupCount> lanes{};
    for (std::size_t lane = 0; lane < kTiGroupCount; ++lane) {
        lanes[lane] = ti_rotated_lane(lane, rotation);
    }
    for (std::size_t record = 0; record < values.size();
         record += kTiGroupCount) {
        for (std::size_t lane = 0; lane < kTiGroupCount; ++lane) {
            const std::uint16_t other = base[record + lanes[lane]];
            std::uint16_t& value = values[record + lane];
            value =
                static_cast<std::uint16_t>(add ? value + other : value - other);
        }
    }
}

// 近场单元：|dx|、|dy| 都不超过 kTiNearRadius。
[[nodiscard]] inline bool ti_near(int dx, int dy) noexcept {
    return dx >= -kTiNearRadius && dx <= kTiNearRadius &&
           dy >= -kTiNearRadius && dy <= kTiNearRadius;
}

[[nodiscard]] inline std::size_t ti_near_cell(int dx, int dy) noexcept {
    return static_cast<std::size_t>(dy + kTiNearRadius) * kTiNearWidth +
           static_cast<std::size_t>(dx + kTiNearRadius);
}

// 稠密化之前的远场单元（ti_cell_map 的下标）。
[[nodiscard]] inline std::size_t ti_raw_cell(
    int dx, int dy, const TiMetadata& metadata,
    std::span<const std::uint16_t> distance_bin) noexcept {
    const auto adx = static_cast<std::size_t>(std::abs(dx));
    const auto ady = static_cast<std::size_t>(std::abs(dy));
    const std::size_t quadrant = (dx < 0 ? 1U : 0U) + (dy < 0 ? 2U : 0U);
    const std::size_t x_code = ti_x_code(metadata, adx);
    const std::size_t y_code = ti_y_code(metadata, ady);
    return ((quadrant * ti_x_values(metadata) + x_code) *
                ti_y_values(metadata) +
            y_code) *
               metadata.distance_bins +
           distance_bin[std::max(adx, ady)];
}

// 原始单元 -> 稠密编号（按原始编号递增分配）；虚拟平面上从未出现的远场
// 单元为 kTiNoCell。构建与加载用同一函数，cell_count 必须等于编号数。
[[nodiscard]] inline std::vector<std::uint16_t> ti_cell_map(
    const TiMetadata& metadata, std::span<const std::uint16_t> distance_bin) {
    std::vector<std::uint16_t> map(ti_raw_cells(metadata), kTiNoCell);
    const int max_x = static_cast<int>(metadata.grid_width) - 1;
    const int max_y = static_cast<int>(metadata.grid_height) - 1;
    for (int dy = -max_y; dy <= max_y; ++dy) {
        for (int dx = -max_x; dx <= max_x; ++dx) {
            if (!ti_near(dx, dy)) {
                map[ti_raw_cell(dx, dy, metadata, distance_bin)] = 0;
            }
        }
    }
    std::size_t next = 0;
    for (std::uint16_t& cell : map) {
        if (cell != kTiNoCell) {
            cell = static_cast<std::uint16_t>(
                std::min<std::size_t>(next++, kTiNoCell));
        }
    }
    return map;
}

// 偏移差分的预测单元（稠密编号，没有时为 kTiNoCell）：y 为同一象限、
// x 码与距离段上 y 码小 1 的单元，bin 为同一象限、x 码与 y 码上距离段小 1
// 的单元。两者都小于本单元（稠密编号按原始编号递增）。带内的单元也只用
// 这两种预测：再按近一个带、余数相同的单元预测（第三步差分），x 带 31 / 61
// 的帧反而大 1 MB。
struct TiPredictors {
    std::vector<std::uint16_t> y;
    std::vector<std::uint16_t> bin;
};

[[nodiscard]] inline TiPredictors ti_offset_predictors(
    const TiMetadata& metadata, std::span<const std::uint16_t> cell_map) {
    TiPredictors result;
    result.y.assign(metadata.cell_count, kTiNoCell);
    result.bin.assign(metadata.cell_count, kTiNoCell);
    const std::size_t bins = metadata.distance_bins;
    const std::size_t y_values = ti_y_values(metadata);
    for (std::size_t raw = 0; raw < cell_map.size(); ++raw) {
        const std::uint16_t cell = cell_map[raw];
        if (cell == kTiNoCell || cell >= metadata.cell_count) {
            continue;
        }
        if (raw % bins != 0U) {
            result.bin[cell] = cell_map[raw - 1U];
        }
        if (raw / bins % y_values != 0U) {
            result.y[cell] = cell_map[raw - bins];
        }
    }
    return result;
}

[[nodiscard]] std::vector<std::uint8_t> serialize_ti_header(
    const TiMetadata& metadata);
// 校验 magic/版本/头长并解析；不检查载荷（由调用方核对尺寸与校验和）。
[[nodiscard]] TiMetadata parse_ti_header(std::span<const std::uint8_t> image);

}  // namespace vtr_exact
