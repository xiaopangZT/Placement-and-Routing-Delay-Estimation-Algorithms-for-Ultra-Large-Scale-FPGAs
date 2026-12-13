#pragma once

// 运行期 TI 表：校验 ti_tables.bin 并原地解码平面，按 W 模型
//   近场：min_{w ∈ Arr(to)} near[from][D][w] + arrival[to][w]
//   远场：min_{w ∈ Arr(to)} plane[from][D][lane(w)] + offset[from][cell][w]
//                          + arrival[to][w]
// 给出平移不变的精确代价近似（格式见 ti_format.hpp），再对被 Gap Block
// 列阻断的几何做结构化修正（穿越 / 上下绕行 / 列内左右绕行）。任何到达线
// 最多落在 2 个 lane 上的 To 端口都可查询。每个 From 端口（source）指向
// 一张平面表（含近场）与一张偏移表，各带 lane 轮换（自有、混合、别名）。
// 另外，只经自身 Net 离开的驱动端 Z_w 有表时，它的到达端口 I_w 借用同一
// 张表并平移 Net 位移 δ_w：T(I_w, D) = T(Z_w, D + δ_w)（精确等式）。

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <span>
#include <vector>
#if defined(__SSE2__)
#include <emmintrin.h>
#endif
#if defined(__x86_64__) && defined(__GNUC__)
#include <immintrin.h>
// 批处理的 AVX2 内核按运行期 CPU 检测分派（MapLookahead::estimate_bucket），
// 编译选项不变。
#define VTR_EXACT_TI_AVX2 1
#endif

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/ti_format.hpp"

namespace vtr_exact {

// 一个 To 端口的到达代价：它的到达线所在的 2 个 lane（只有 1 个时第二项
// 重复第一项、代价全为 kTiMissing），每个 lane 24 个槽位的代价，以及
// lane * 24（无轮换时槽位记录内的起点，热循环里省一次乘法）。
struct alignas(64) TiTarget {
    std::uint16_t cost[2][kTiLaneSlots]{};
    std::uint8_t lane[2]{};
    std::uint8_t lane_slot[2]{};
};

// 表 lane：轮换 rotation 的 source 在 To 端口第 k 个 lane 上读的 lane；
// kRotated 为假时调用方保证轮换为 0（自有表），直接用 To 端口的 lane。
template <bool kRotated>
[[nodiscard]] inline std::size_t ti_table_lane(const TiTarget& target,
                                               std::size_t k,
                                               unsigned rotation) noexcept {
    if constexpr (kRotated) {
        return (target.lane[k] + kTiGroupCount - rotation) % kTiGroupCount;
    } else {
        return target.lane[k];
    }
}

// 同上，乘以 kTiLaneSlots（槽位记录内的起点）。
template <bool kRotated>
[[nodiscard]] inline std::size_t ti_table_slot(const TiTarget& target,
                                               std::size_t k,
                                               unsigned rotation) noexcept {
    if constexpr (kRotated) {
        return ti_table_lane<true>(target, k, rotation) * kTiLaneSlots;
    } else {
        return target.lane_slot[k];
    }
}

// 远场：min_k min_s plane[lane_k] + offset[lane_k][s] + cost[k][s]，各项
// 饱和到 0xFFFF（缺失值）。平面与偏移分别查 lane_k - 各自的轮换。
template <bool kRotated = true>
[[nodiscard]] inline std::uint32_t ti_far_min(
    const std::uint16_t* record, const std::uint8_t* offsets,
    const TiTarget& target, unsigned plane_rotation,
    unsigned offset_rotation) noexcept {
#if defined(__SSE2__)
    const __m128i zero = _mm_setzero_si128();
    const __m128i flip = _mm_set1_epi16(-32768);
    // SSE2 只有有符号 16 位 min：异或 0x8000 把无符号序映射过去。
    __m128i best = _mm_set1_epi16(0x7FFF);
    for (std::size_t k = 0; k < 2; ++k) {
        const std::size_t plane_lane =
            ti_table_lane<kRotated>(target, k, plane_rotation);
        const __m128i base =
            _mm_set1_epi16(static_cast<short>(record[plane_lane]));
        const std::uint8_t* const values =
            offsets + ti_table_slot<kRotated>(target, k, offset_rotation);
        const __m128i low =
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(values));
        const __m128i high =
            _mm_loadl_epi64(reinterpret_cast<const __m128i*>(values + 16));
        const std::uint16_t* const cost = target.cost[k];
        const __m128i first = _mm_adds_epu16(
            _mm_adds_epu16(_mm_unpacklo_epi8(low, zero), base),
            _mm_load_si128(reinterpret_cast<const __m128i*>(cost)));
        const __m128i second = _mm_adds_epu16(
            _mm_adds_epu16(_mm_unpackhi_epi8(low, zero), base),
            _mm_load_si128(reinterpret_cast<const __m128i*>(cost + 8)));
        const __m128i third = _mm_adds_epu16(
            _mm_adds_epu16(_mm_unpacklo_epi8(high, zero), base),
            _mm_load_si128(reinterpret_cast<const __m128i*>(cost + 16)));
        best = _mm_min_epi16(best, _mm_xor_si128(first, flip));
        best = _mm_min_epi16(best, _mm_xor_si128(second, flip));
        best = _mm_min_epi16(best, _mm_xor_si128(third, flip));
    }
    best = _mm_min_epi16(best, _mm_shuffle_epi32(best, 0x4E));
    best = _mm_min_epi16(best, _mm_shuffle_epi32(best, 0xB1));
    best = _mm_min_epi16(best, _mm_shufflelo_epi16(best, 0xB1));
    return (static_cast<std::uint32_t>(_mm_cvtsi128_si32(best)) & 0xFFFFU) ^
           0x8000U;
#else
    std::uint32_t best = kTiMissing;
    for (std::size_t k = 0; k < 2; ++k) {
        const std::size_t plane_lane =
            ti_table_lane<kRotated>(target, k, plane_rotation);
        const std::size_t offset_slot =
            ti_table_slot<kRotated>(target, k, offset_rotation);
        for (std::size_t slot = 0; slot < kTiLaneSlots; ++slot) {
            const std::uint32_t partial = std::min<std::uint32_t>(
                std::uint32_t{record[plane_lane]} + offsets[offset_slot + slot],
                kTiMissing);
            best =
                std::min(best, std::min<std::uint32_t>(
                                   partial + target.cost[k][slot], kTiMissing));
        }
    }
    return best;
#endif
}

// 近场：min_k min_s near[lane_k][s] + cost[k][s]，饱和到 0xFFFF。
template <bool kRotated = true>
[[nodiscard]] inline std::uint32_t ti_near_min(const std::uint16_t* near,
                                               const TiTarget& target,
                                               unsigned rotation) noexcept {
#if defined(__SSE2__)
    const __m128i flip = _mm_set1_epi16(-32768);
    __m128i best = _mm_set1_epi16(0x7FFF);
    for (std::size_t k = 0; k < 2; ++k) {
        const std::uint16_t* const values =
            near + ti_table_slot<kRotated>(target, k, rotation);
        const std::uint16_t* const cost = target.cost[k];
        for (std::size_t part = 0; part < kTiLaneSlots; part += 8) {
            const __m128i sum = _mm_adds_epu16(
                _mm_loadu_si128(
                    reinterpret_cast<const __m128i*>(values + part)),
                _mm_load_si128(reinterpret_cast<const __m128i*>(cost + part)));
            best = _mm_min_epi16(best, _mm_xor_si128(sum, flip));
        }
    }
    best = _mm_min_epi16(best, _mm_shuffle_epi32(best, 0x4E));
    best = _mm_min_epi16(best, _mm_shuffle_epi32(best, 0xB1));
    best = _mm_min_epi16(best, _mm_shufflelo_epi16(best, 0xB1));
    return (static_cast<std::uint32_t>(_mm_cvtsi128_si32(best)) & 0xFFFFU) ^
           0x8000U;
#else
    std::uint32_t best = kTiMissing;
    for (std::size_t k = 0; k < 2; ++k) {
        const std::uint16_t* const values =
            near + ti_table_slot<kRotated>(target, k, rotation);
        for (std::size_t slot = 0; slot < kTiLaneSlots; ++slot) {
            best = std::min(
                best, std::min<std::uint32_t>(
                          std::uint32_t{values[slot]} + target.cost[k][slot],
                          kTiMissing));
        }
    }
    return best;
#endif
}

#if defined(VTR_EXACT_TI_AVX2)
// AVX2 版本（与 ti_far_min / ti_near_min 逐值相同）：两个 lane 的 48 个槽位
// 分三个 256 位向量（lane 0 的 0..15、lane 1 的 0..15、两个 lane 的
// 16..23），无符号 min，phminposuw 归约。调用方必须在 target("avx2") 的
// 函数里，并且 CPU 支持 AVX2。
template <bool kRotated>
[[gnu::target("avx2"), gnu::always_inline]] inline std::uint32_t
ti_far_min_avx2(const std::uint16_t* record, const std::uint8_t* offsets,
                const TiTarget& target, unsigned plane_rotation,
                unsigned offset_rotation) noexcept {
    const std::uint8_t* const values0 =
        offsets + ti_table_slot<kRotated>(target, 0, offset_rotation);
    const std::uint8_t* const values1 =
        offsets + ti_table_slot<kRotated>(target, 1, offset_rotation);
    const __m128i base0 = _mm_set1_epi16(static_cast<short>(
        record[ti_table_lane<kRotated>(target, 0, plane_rotation)]));
    const __m128i base1 = _mm_set1_epi16(static_cast<short>(
        record[ti_table_lane<kRotated>(target, 1, plane_rotation)]));
    const std::uint16_t* const cost0 = target.cost[0];
    const std::uint16_t* const cost1 = target.cost[1];
    const __m256i head0 = _mm256_adds_epu16(
        _mm256_adds_epu16(_mm256_cvtepu8_epi16(_mm_loadu_si128(
                              reinterpret_cast<const __m128i*>(values0))),
                          _mm256_set_m128i(base0, base0)),
        _mm256_loadu_si256(reinterpret_cast<const __m256i*>(cost0)));
    const __m256i head1 = _mm256_adds_epu16(
        _mm256_adds_epu16(_mm256_cvtepu8_epi16(_mm_loadu_si128(
                              reinterpret_cast<const __m128i*>(values1))),
                          _mm256_set_m128i(base1, base1)),
        _mm256_loadu_si256(reinterpret_cast<const __m256i*>(cost1)));
    const __m128i tail_values = _mm_unpacklo_epi64(
        _mm_loadl_epi64(reinterpret_cast<const __m128i*>(values0 + 16)),
        _mm_loadl_epi64(reinterpret_cast<const __m128i*>(values1 + 16)));
    const __m256i tail = _mm256_adds_epu16(
        _mm256_adds_epu16(_mm256_cvtepu8_epi16(tail_values),
                          _mm256_set_m128i(base1, base0)),
        _mm256_set_m128i(
            _mm_load_si128(reinterpret_cast<const __m128i*>(cost1 + 16)),
            _mm_load_si128(reinterpret_cast<const __m128i*>(cost0 + 16))));
    const __m256i best = _mm256_min_epu16(_mm256_min_epu16(head0, head1), tail);
    const __m128i half = _mm_min_epu16(_mm256_castsi256_si128(best),
                                       _mm256_extracti128_si256(best, 1));
    return static_cast<std::uint32_t>(
               _mm_cvtsi128_si32(_mm_minpos_epu16(half))) &
           0xFFFFU;
}

template <bool kRotated>
[[gnu::target("avx2"), gnu::always_inline]] inline std::uint32_t
ti_near_min_avx2(const std::uint16_t* near, const TiTarget& target,
                 unsigned rotation) noexcept {
    const std::uint16_t* const values0 =
        near + ti_table_slot<kRotated>(target, 0, rotation);
    const std::uint16_t* const values1 =
        near + ti_table_slot<kRotated>(target, 1, rotation);
    const std::uint16_t* const cost0 = target.cost[0];
    const std::uint16_t* const cost1 = target.cost[1];
    // 不用 lambda：lambda 不继承 target("avx2")。
    const __m256i head0 = _mm256_adds_epu16(
        _mm256_loadu_si256(reinterpret_cast<const __m256i*>(values0)),
        _mm256_loadu_si256(reinterpret_cast<const __m256i*>(cost0)));
    const __m256i head1 = _mm256_adds_epu16(
        _mm256_loadu_si256(reinterpret_cast<const __m256i*>(values1)),
        _mm256_loadu_si256(reinterpret_cast<const __m256i*>(cost1)));
    const __m256i tail = _mm256_adds_epu16(
        _mm256_set_m128i(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(values1 + 16)),
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(values0 + 16))),
        _mm256_set_m128i(
            _mm_load_si128(reinterpret_cast<const __m128i*>(cost1 + 16)),
            _mm_load_si128(reinterpret_cast<const __m128i*>(cost0 + 16))));
    const __m256i best = _mm256_min_epu16(_mm256_min_epu16(head0, head1), tail);
    const __m128i half = _mm_min_epu16(_mm256_castsi256_si128(best),
                                       _mm256_extracti128_si256(best, 1));
    return static_cast<std::uint32_t>(
               _mm_cvtsi128_si32(_mm_minpos_epu16(half))) &
           0xFFFFU;
}
#endif

// 一次 TI 查表要读的三处：from 平面上位移 D 的记录（远场）、偏移记录或
// 近场记录、To 端口的到达代价。算地址与取数分开，批处理时可以先为一批
// 行算好地址并预取，再统一取数（TiTables::probe_cost）。近场随平面表，
// 用平面轮换。
struct TiProbe {
    const std::uint16_t* record{};
    const void* values{};
    const TiTarget* target{};
    std::uint8_t plane_rotation{};
    std::uint8_t offset_rotation{};
    bool near{};
};

// blocked_cost 的穿越 / 绕行候选：查表地址、附加代价与种类。同一 Block
// 行带的穿越与上下绕行最多 3 个，Block 列内的左右绕行最多 2 个。
struct TiDetours {
    static constexpr std::size_t kMaximum = 5;
    static constexpr std::uint8_t kCrossing = 0;   // 水平穿越 Block
    static constexpr std::uint8_t kRowDetour = 1;  // 经行带上 / 下的空行
    static constexpr std::uint8_t kColumnDetour = 2;  // 经列左 / 右的空列
    TiProbe probes[kMaximum];
    TotalDelay extra[kMaximum]{};
    std::uint8_t kind[kMaximum]{};
    std::uint8_t count{};
};

// 绕行候选的罚项（万分之一）：上下 / 左右绕行要多转弯、多穿越 Gap Line，
// 按查表值偏低。两端同在一条行带时，结果若低于穿越候选，乘以
// 1 + kTiRowDetourPenalty（不超过穿越、不低于直接查表）；两端在 Block 列内
// 且左右绕行胜出时乘以 1 + kTiColumnDetourPenalty。系数在精确标签验证集上
// 选定（VAL-P +0.028、VAL-C +0.031）。
inline constexpr TotalDelay kTiRowDetourPenalty = 300;
inline constexpr TotalDelay kTiColumnDetourPenalty = 200;

class TiTables;

// 查表地址与 Line 延时要读的小表，按固定布局放在一块连续内存里（TiTables
// 加载时建，内容与它的各张表及架构的 Line 前缀和相同）：批处理只占一个基址
// 寄存器，各表的偏移、平面宽度与中心都是编译期常量（网格是 Architecture 的
// 常量，加载时已核对）。远场单元映射 cell_map 的长度随镜像而定，紧接在本
// 结构之后。
struct TiGeometry {
    static constexpr int kCenterX = Architecture::kGridWidth - 1;
    static constexpr int kCenterY = Architecture::kGridHeight - 1;
    static constexpr std::size_t kWidth = 2U * Architecture::kGridWidth - 1U;
    static constexpr std::size_t kHeight = 2U * Architecture::kGridHeight - 1U;
    static constexpr std::size_t kDistances = std::max<std::size_t>(
        Architecture::kGridWidth, Architecture::kGridHeight);

    std::uint32_t cell_x[kWidth];   // [dx + kCenterX]
    std::uint32_t cell_y[kHeight];  // [dy + kCenterY]
    std::uint32_t row_mask[Architecture::kGridHeight];
    std::uint32_t column_mask[Architecture::kGridWidth];
    TotalDelay vertical_line[Architecture::kGridWidth];  // Line 前缀和 [x]
    TotalDelay horizontal_line[Architecture::kGridHeight];  // [y]
    std::uint16_t distance_bin[kDistances];                 // [max(|dx|, |dy|)]

    [[nodiscard]] const std::uint16_t* cell_map() const noexcept {
        return reinterpret_cast<const std::uint16_t*>(this + 1);
    }
    // 与 Architecture::line_delay_unchecked 相同。
    [[nodiscard]] TotalDelay line(std::uint16_t from_x, std::uint16_t from_y,
                                  std::uint16_t to_x,
                                  std::uint16_t to_y) const noexcept {
        const TotalDelay vertical =
            from_x <= to_x ? vertical_line[to_x] - vertical_line[from_x]
                           : vertical_line[from_x] - vertical_line[to_x];
        const TotalDelay horizontal =
            from_y <= to_y ? horizontal_line[to_y] - horizontal_line[from_y]
                           : horizontal_line[from_y] - horizontal_line[to_y];
        return vertical + horizontal;
    }
};

// 一个 From 序号的查表地址计算（与 TiTables::probe 相同）：批处理在桶开始
// 时取一次，热循环只读这些局部值，不必每行经 TiTables 的成员重新加载
// 表指针（对 Pending 等的指针写入会让编译器以为成员可能被改）。
class TiProber {
public:
    [[nodiscard]] TiProbe probe(std::size_t to, int dx, int dy) const noexcept;
    // 平面表或偏移表带 lane 轮换（混合 / 别名端口）；为假时可以用
    // probe_cost<false> / prefetch<false>。
    [[nodiscard]] bool rotated() const noexcept {
        return plane_rotation_ != 0U || offset_rotation_ != 0U;
    }
    // 与 TiTables::needs_detour 相同：先只看两张掩码（绝大多数行到此为止）。
    [[nodiscard]] bool needs_detour(const TiTables& tables, int ax, int ay,
                                    int bx, int by) const noexcept;
    // 位移在虚拟平面内（TiTables::cost 不返回 kUnreachable 的范围）。两端
    // 都在网格上时总成立；平移后的位移要先检查。
    [[nodiscard]] static bool covers(int dx, int dy) noexcept {
        return dx >= -TiGeometry::kCenterX && dx <= TiGeometry::kCenterX &&
               dy >= -TiGeometry::kCenterY && dy <= TiGeometry::kCenterY;
    }
    // 与 Architecture::line_delay_unchecked 相同（读 TiGeometry 里的副本）。
    [[nodiscard]] TotalDelay line(std::uint16_t from_x, std::uint16_t from_y,
                                  std::uint16_t to_x,
                                  std::uint16_t to_y) const noexcept {
        return geometry_->line(from_x, from_y, to_x, to_y);
    }
    // probe 结果里的两个轮换（整个 From 序号相同）。
    [[nodiscard]] std::uint8_t plane_rotation() const noexcept {
        return plane_rotation_;
    }
    [[nodiscard]] std::uint8_t offset_rotation() const noexcept {
        return offset_rotation_;
    }

private:
    friend class TiTables;

    const std::uint16_t* plane_{};
    const std::uint16_t* near_{};
    const std::uint8_t* offsets_{};
    const TiTarget* targets_{};
    const TiGeometry* geometry_{};
    std::uint8_t plane_rotation_{};
    std::uint8_t offset_rotation_{};
};

class TiTables {
public:
    static constexpr std::uint16_t kNoIndex = 0xFFFFU;
    static constexpr TotalDelay kUnreachable = 0xFFFFFFFFU;

    // 校验头、架构指纹与校验和后原地还原平面、近场与偏移（字节拆分、
    // 残差、差分）；image 必须活得比本对象久，且之后不能再按原格式使用。
    // verify_checksum 为假时不对载荷求校验和（约 1 GB）：调用方已核对过
    // 它的来源，例如嵌入镜像的帧校验和（decompress_image）。
    TiTables(std::span<std::uint8_t> image, const Architecture& architecture,
             bool verify_checksum = true);

    // From 端口的序号，没有表时为 kNoIndex。下面各查询的 from 参数都是这个
    // 序号。
    [[nodiscard]] std::uint16_t from_index(PortId port) const noexcept {
        return from_index_[port];
    }
    // From 序号总数：前 metadata().source_count 个来自镜像，其后是借用
    // 驱动端表并平移的到达端口 I_w。
    [[nodiscard]] std::size_t source_count() const noexcept {
        return sources_.size();
    }
    // 查表位移另加的平移（只有 I_w 不为零）：调用方查 (dx + shift_x,
    // dy + shift_y)，即 blocked_cost 的 shift 参数。
    [[nodiscard]] bool shifted(std::size_t from) const noexcept {
        return sources_[from].shift_x != 0 || sources_[from].shift_y != 0;
    }
    [[nodiscard]] int shift_x(std::size_t from) const noexcept {
        return sources_[from].shift_x;
    }
    [[nodiscard]] int shift_y(std::size_t from) const noexcept {
        return sources_[from].shift_y;
    }
    // 可作为 To 端口查询（有到达线且落在至多 2 个 lane 上）时为端口号，
    // 否则 kNoIndex。
    [[nodiscard]] std::uint16_t to_index(PortId port) const noexcept {
        return to_index_[port];
    }
    [[nodiscard]] const TiMetadata& metadata() const noexcept {
        return metadata_;
    }

    // 位移 (dx, dy) 的平移不变代价；超出虚拟平面或不可达为 kUnreachable。
    [[nodiscard]] TotalDelay cost(std::size_t from, std::size_t to, int dx,
                                  int dy) const noexcept;
    // cost 的两步：probe 只算地址（位移必须在虚拟平面内，两端都在网格内时
    // 总是成立），probe_cost 取数求最小值，不可达为 kUnreachable。
    [[nodiscard]] TiProbe probe(std::size_t from, std::size_t to, int dx,
                                int dy) const noexcept {
        return prober(from).probe(to, dx, dy);
    }
    // From 序号 from 的地址计算器（见 TiProber）。
    [[nodiscard]] TiProber prober(std::size_t from) const noexcept;
    // kRotated 为假时调用方保证 probe 的两个轮换都是 0（TiProber::rotated
    // 为假），省掉 lane 轮换的计算，结果相同。
    template <bool kRotated = true>
    [[nodiscard]] static TotalDelay probe_cost(const TiProbe& probe) noexcept;
    // 预取 probe 将读的平面记录与两个 lane 的偏移（或近场）槽位。
    template <bool kRotated = true>
    static void prefetch(const TiProbe& probe) noexcept;
    // blocked_cost 会考虑穿越 / 绕行候选时为 true（与 detour_cost 的条件
    // 相同）：两端同在某 Block 的行范围内且分处它左右两侧，或同在竖直不可
    // 穿越的 Block 列内且被它上下隔开。为 false 时 blocked_cost（无平移）
    // 就等于 cost。
    [[nodiscard]] bool needs_detour(int ax, int ay, int bx,
                                    int by) const noexcept {
        const std::uint32_t across = row_mask_[static_cast<std::size_t>(ay)] &
                                     row_mask_[static_cast<std::size_t>(by)];
        const std::uint32_t inside =
            column_mask_[static_cast<std::size_t>(ax)] &
            column_mask_[static_cast<std::size_t>(bx)];
        if ((across | inside) == 0U) {
            return false;
        }
        for (std::uint32_t mask = across; mask != 0U; mask &= mask - 1U) {
            const Block& block =
                blocks_[static_cast<std::size_t>(std::countr_zero(mask))];
            if (std::min(ax, bx) < block.left &&
                std::max(ax, bx) > block.right) {
                return true;
            }
        }
        for (std::uint32_t mask = inside; mask != 0U; mask &= mask - 1U) {
            const Block& block =
                blocks_[static_cast<std::size_t>(std::countr_zero(mask))];
            if (std::min(ay, by) < block.lower &&
                std::max(ay, by) > block.upper) {
                return true;
            }
        }
        return false;
    }
    // 从 (ax, ay) 到 (bx, by) 的 TI 代价加上 Line 延时 line，查表位移另加
    // (shift_x, shift_y)：第一跳被 Block 改变落点时，源端口平面平移名义位移
    // 后即“从落点出发”。两端同在一条 Block 行带且分处 Block 两侧时，取穿越
    // 与上下绕行的最小值；两端同在 Block 列内且被 Block 竖直隔开时，取左右
    // 绕行的最小值；再与直接查表取较大者，加上 line 后按绕行罚项调整
    // （combine_detours）。不可达为 kUnreachable。
    [[nodiscard]] TotalDelay blocked_cost(std::size_t from, std::size_t to,
                                          int ax, int ay, int bx, int by,
                                          int shift_x, int shift_y,
                                          TotalDelay line) const noexcept;
    // blocked_cost（无平移）的两步形式，供批处理预取：detour_probes 写出
    // 候选（needs_detour 为 true 时调用），combine_detours 用直接查表的
    // 结果 direct（不可达时不调用）、候选与 line 求出与 blocked_cost 相同
    // 的值。
    void detour_probes(std::size_t from, std::size_t to, int ax, int ay, int bx,
                       int by, TiDetours& detours) const noexcept {
        detour_probes(from, to, ax, ay, bx, by, 0, 0, detours);
    }
    // 同上，查表位移另加 (shift_x, shift_y)（blocked_cost 带平移时的候选）。
    void detour_probes(std::size_t from, std::size_t to, int ax, int ay, int bx,
                       int by, int shift_x, int shift_y,
                       TiDetours& detours) const noexcept {
        detour_probes(from, to, ax, ay, bx, by, shift_x, shift_y,
                      row_mask_[static_cast<std::size_t>(ay)] &
                          row_mask_[static_cast<std::size_t>(by)],
                      column_mask_[static_cast<std::size_t>(ax)] &
                          column_mask_[static_cast<std::size_t>(bx)],
                      detours);
    }
    [[nodiscard]] static TotalDelay combine_detours(TotalDelay direct,
                                                    const TiDetours& detours,
                                                    TotalDelay line) noexcept {
        TotalDelay best = kUnreachable;
        TotalDelay crossing = kUnreachable;
        std::uint8_t best_kind = TiDetours::kCrossing;
        for (std::size_t index = 0; index < detours.count; ++index) {
            const TotalDelay value = probe_cost(detours.probes[index]);
            if (value == kUnreachable) {
                continue;
            }
            const TotalDelay candidate = value + detours.extra[index];
            if (detours.kind[index] == TiDetours::kCrossing) {
                crossing = std::min(crossing, candidate);
            }
            if (candidate < best) {
                best = candidate;
                best_kind = detours.kind[index];
            }
        }
        if (best == kUnreachable) {
            return direct + line;
        }
        TotalDelay total = std::max(direct, best) + line;
        if (crossing != kUnreachable) {
            const TotalDelay through = crossing + line;
            if (total < through) {
                total = std::max(
                    direct + line,
                    std::min(through,
                             total + total * kTiRowDetourPenalty / 10000U));
            }
        } else if (best_kind == TiDetours::kColumnDetour && best > direct) {
            total += total * kTiColumnDetourPenalty / 10000U;
        }
        return total;
    }
    void prefetch(std::size_t from, std::size_t to, int dx,
                  int dy) const noexcept {
        prefetch(probe(from, to, dx, dy));
    }

private:
    struct Block {
        int left{};
        int right{};
        int lower{};
        int upper{};
        bool horizontal_crossable{};
        TotalDelay horizontal_cost{};
    };

    // 一个 From 序号的三张表（已解码）与轮换。
    struct Source {
        const std::uint16_t* plane{};   // [D][lane]
        const std::uint16_t* near{};    // [near_cell][slot]
        const std::uint8_t* offsets{};  // [cell][slot]
        std::int16_t shift_x{};
        std::int16_t shift_y{};
        std::uint8_t plane_rotation{};
        std::uint8_t offset_rotation{};
    };

    [[nodiscard]] std::size_t position(int dx, int dy) const noexcept {
        return static_cast<std::size_t>(dy + center_y_) * width_ +
               static_cast<std::size_t>(dx + center_x_);
    }
    void detour_probes(std::size_t from, std::size_t to, int ax, int ay, int bx,
                       int by, int shift_x, int shift_y, std::uint32_t across,
                       std::uint32_t inside, TiDetours& detours) const noexcept;
    void decode_offsets(std::uint8_t* offsets,
                        std::span<const std::uint16_t> tables);
    void decode_planes(std::uint16_t* planes,
                       std::span<const std::uint16_t> tables);
    void decode_near(std::uint16_t* near, const std::uint16_t* planes);
    void add_driver_sources(const Architecture& architecture);

    TiMetadata metadata_;
    TiLayout layout_;
    std::vector<std::uint16_t> from_index_;  // [port] -> From 序号
    std::vector<Source> sources_;            // [From 序号]
    std::vector<std::uint16_t> to_index_;    // [port] -> port 或 kNoIndex
    std::vector<TiTarget> targets_;          // [port]
    std::size_t width_{};
    int center_x_{};
    int center_y_{};
    int grid_width_{};
    int grid_height_{};
    // 远场单元：ti_raw_cell 拆成只依赖 dx、只依赖 dy 与只依赖距离的三项，
    // cell_map_[cell_x_[dx + cx] + cell_y_[dy + cy] + distance_bin_[距离]]。
    std::vector<std::uint32_t> cell_x_;  // 象限的 x 部分与 x 码
    std::vector<std::uint32_t> cell_y_;  // 象限的 y 部分与 y 码
    std::vector<std::uint16_t> distance_bin_;
    std::vector<std::uint16_t> cell_map_;  // 原始单元 -> 稠密编号
    std::vector<Block> blocks_;
    // 位掩码：row_mask_[y] 为行范围含 y 的 Block；column_mask_[x] 为列范围
    // 含 x 且竖直不可穿越的 Block。
    std::vector<std::uint32_t> row_mask_;
    std::vector<std::uint32_t> column_mask_;
    // 上面各表与架构 Line 前缀和的固定布局副本（TiProber 用），其后是
    // cell_map。
    std::unique_ptr<std::byte[]> geometry_storage_;
    const TiGeometry* geometry_{};
};

inline TotalDelay TiTables::cost(std::size_t from, std::size_t to, int dx,
                                 int dy) const noexcept {
    if (dx < -center_x_ || dx > center_x_ || dy < -center_y_ ||
        dy > center_y_) {
        return kUnreachable;
    }
    return probe_cost(probe(from, to, dx, dy));
}

inline TiProber TiTables::prober(std::size_t from) const noexcept {
    TiProber result;
    const Source& source = sources_[from];
    result.plane_ = source.plane;
    result.near_ = source.near;
    result.offsets_ = source.offsets;
    result.targets_ = targets_.data();
    result.geometry_ = geometry_;
    result.plane_rotation_ = source.plane_rotation;
    result.offset_rotation_ = source.offset_rotation;
    return result;
}

inline TiProbe TiProber::probe(std::size_t to, int dx, int dy) const noexcept {
    TiProbe result;
    result.target = targets_ + to;
    result.plane_rotation = plane_rotation_;
    result.offset_rotation = offset_rotation_;
    result.near = ti_near(dx, dy);
    if (result.near) {
        result.values = near_ + ti_near_cell(dx, dy) * kTiSlots;
    } else {
        const auto x = static_cast<std::size_t>(dx + TiGeometry::kCenterX);
        const auto y = static_cast<std::size_t>(dy + TiGeometry::kCenterY);
        const auto distance =
            static_cast<std::size_t>(std::max(std::abs(dx), std::abs(dy)));
        const TiGeometry& geometry = *geometry_;
        result.record = plane_ + (y * TiGeometry::kWidth + x) * kTiGroupCount;
        result.values =
            offsets_ +
            std::size_t{
                geometry.cell_map()[geometry.cell_x[x] + geometry.cell_y[y] +
                                    geometry.distance_bin[distance]]} *
                kTiSlots;
    }
    return result;
}

inline bool TiProber::needs_detour(const TiTables& tables, int ax, int ay,
                                   int bx, int by) const noexcept {
    const TiGeometry& geometry = *geometry_;
    if ((geometry.row_mask[static_cast<std::size_t>(ay)] &
         geometry.row_mask[static_cast<std::size_t>(by)]) == 0U &&
        (geometry.column_mask[static_cast<std::size_t>(ax)] &
         geometry.column_mask[static_cast<std::size_t>(bx)]) == 0U) {
        return false;
    }
    return tables.needs_detour(ax, ay, bx, by);
}

template <bool kRotated>
inline TotalDelay TiTables::probe_cost(const TiProbe& probe) noexcept {
    const std::uint32_t body =
        probe.near
            ? ti_near_min<kRotated>(
                  static_cast<const std::uint16_t*>(probe.values),
                  *probe.target, probe.plane_rotation)
            : ti_far_min<kRotated>(
                  probe.record, static_cast<const std::uint8_t*>(probe.values),
                  *probe.target, probe.plane_rotation, probe.offset_rotation);
    return body >= kTiMissing ? kUnreachable : body;
}

#if defined(VTR_EXACT_TI_AVX2)
// TiTables::probe_cost 的 AVX2 版本（结果相同）。
template <bool kRotated>
[[gnu::target("avx2"), gnu::always_inline]] inline TotalDelay
ti_probe_cost_avx2(const TiProbe& probe) noexcept {
    const std::uint32_t body =
        probe.near
            ? ti_near_min_avx2<kRotated>(
                  static_cast<const std::uint16_t*>(probe.values),
                  *probe.target, probe.plane_rotation)
            : ti_far_min_avx2<kRotated>(
                  probe.record, static_cast<const std::uint8_t*>(probe.values),
                  *probe.target, probe.plane_rotation, probe.offset_rotation);
    return body >= kTiMissing ? TiTables::kUnreachable : body;
}

// CPU 是否支持 AVX2（批处理内核的运行期分派）。
[[nodiscard]] inline bool ti_cpu_has_avx2() noexcept {
    return __builtin_cpu_supports("avx2") != 0;
}
#else
[[nodiscard]] inline bool ti_cpu_has_avx2() noexcept { return false; }
#endif

template <bool kRotated>
inline void TiTables::prefetch(const TiProbe& probe) noexcept {
    const unsigned rotation =
        probe.near ? probe.plane_rotation : probe.offset_rotation;
    const std::size_t first =
        ti_table_slot<kRotated>(*probe.target, 0, rotation);
    const std::size_t second =
        ti_table_slot<kRotated>(*probe.target, 1, rotation);
    if (probe.near) {
        const auto* const values =
            static_cast<const std::uint16_t*>(probe.values);
        __builtin_prefetch(values + first);
        __builtin_prefetch(values + first + kTiLaneSlots - 1U);
        __builtin_prefetch(values + second);
        __builtin_prefetch(values + second + kTiLaneSlots - 1U);
        return;
    }
    const auto* const values = static_cast<const std::uint8_t*>(probe.values);
    __builtin_prefetch(probe.record);
    __builtin_prefetch(values + first);
    __builtin_prefetch(values + second + kTiLaneSlots - 1U);
}

inline TotalDelay TiTables::blocked_cost(std::size_t from, std::size_t to,
                                         int ax, int ay, int bx, int by,
                                         int shift_x, int shift_y,
                                         TotalDelay line) const noexcept {
    const TotalDelay direct =
        cost(from, to, bx - ax + shift_x, by - ay + shift_y);
    if (direct == kUnreachable) {
        return direct;
    }
    const std::uint32_t across = row_mask_[static_cast<std::size_t>(ay)] &
                                 row_mask_[static_cast<std::size_t>(by)];
    const std::uint32_t inside = column_mask_[static_cast<std::size_t>(ax)] &
                                 column_mask_[static_cast<std::size_t>(bx)];
    if ((across | inside) == 0U) {
        return direct + line;
    }
    TiDetours detours;
    detour_probes(from, to, ax, ay, bx, by, shift_x, shift_y, across, inside,
                  detours);
    return combine_detours(direct, detours, line);
}

}  // namespace vtr_exact
