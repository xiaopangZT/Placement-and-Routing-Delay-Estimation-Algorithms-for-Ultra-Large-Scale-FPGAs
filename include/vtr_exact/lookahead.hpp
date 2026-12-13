#pragma once

// Map Lookahead：从嵌入的 .bin 读剖面表，快速估计 from→to 延时。
// 远距离剖面按源端口合成平面（见 source_plane），每次查询一次访存。
// 剖面 ≈ source(端口→wire) + wire_map(dx,dy) [+ 同 wire 终点接入]；
// estimate_delay 再叠 Line 延时与校准修正。挂接 TI 表后，From 端口在表内
// 且 To 端口可查询（ti_tables.hpp）的请求改用平移不变精确表 + Line。官方
// 请求走 estimate_batch：按 From 端口分桶、两阶段预取，结果与逐行相同。

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/compressed_image.hpp"
#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/ti_tables.hpp"

namespace vtr_exact {

struct QueryGeometry {
    std::uint16_t from_x{};
    std::uint16_t from_y{};
    std::uint16_t to_x{};
    std::uint16_t to_y{};
    std::int32_t dx{};
    std::int32_t dy{};
    std::uint8_t direction{};
    std::uint8_t bucket{};
    std::uint32_t coordinate{};
};

[[nodiscard]] inline QueryGeometry make_query_geometry(
    const Architecture& architecture, Node from, Node to) noexcept {
    QueryGeometry geometry;
    geometry.from_x = architecture.x_of(from.inst);
    geometry.from_y = architecture.y_of(from.inst);
    geometry.to_x = architecture.x_of(to.inst);
    geometry.to_y = architecture.y_of(to.inst);
    geometry.dx = static_cast<std::int32_t>(geometry.to_x) - geometry.from_x;
    geometry.dy = static_cast<std::int32_t>(geometry.to_y) - geometry.from_y;
    geometry.direction = static_cast<std::uint8_t>(
        calibration_direction_index(geometry.dx, geometry.dy));
    geometry.bucket = static_cast<std::uint8_t>(calibration_distance_bucket(
        std::max(std::abs(geometry.dx), std::abs(geometry.dy))));
    constexpr std::int32_t kDxMin =
        -static_cast<std::int32_t>(Architecture::kGridWidth) + 1;
    constexpr std::int32_t kDyMin =
        -static_cast<std::int32_t>(Architecture::kGridHeight) + 1;
    constexpr std::uint32_t kMapWidth =
        static_cast<std::uint32_t>(Architecture::kGridWidth) * 2U - 1U;
    geometry.coordinate =
        static_cast<std::uint32_t>(geometry.dy - kDyMin) * kMapWidth +
        static_cast<std::uint32_t>(geometry.dx - kDxMin);
    return geometry;
}

// estimate_batch / estimate_buckets 的工作区；调用方跨批复用，避免反复
// 分配。
struct EstimateScratch {
    // 桶内每小批先算地址并预取、再统一取数的行数。
    static constexpr std::size_t kBlock = 64;
    // 一行的取数信息：TiProbe 的三个地址（两个轮换是桶的常量，取数时补上）
    // 与 Line。标志与第一跳延时合在一个字里（没有 bool / uint8 的存储：
    // 它们可能与任何对象重叠，编译器会在其后重新装载各表指针）。
    struct Pending {
        static constexpr std::uint32_t kFast = 1U;  // 走批处理取数
        // 候选在 detours[同一下标]
        static constexpr std::uint32_t kDetour = 2U;
        static constexpr std::uint32_t kNear = 4U;  // 近场（TiProbe::near）
        // 高 16 位：detour 时 combine_detours 之后另加的延时：不规则第一跳的
        // Net 延时，或到达子桶里最后一段 Net 的 line(Y, X)（两者不同时出现；
        // 绕行罚项按 line 不含它的总值计）。无绕行时已计入 line。
        static constexpr unsigned kHopShift = 16U;

        const std::uint16_t* record{};
        const void* values{};
        const TiTarget* target{};
        TotalDelay line{};
        std::uint32_t flags{};
    };
    static_assert(sizeof(Pending) == 32U);

    std::vector<std::uint32_t> counts;   // 桶起点（前缀和）
    std::vector<std::uint32_t> cursors;  // 分桶 / 取回时的游标
    std::vector<std::uint16_t> keys;     // [输入行] -> 桶
    std::vector<RequestEndpoints> sorted;
    std::vector<TotalDelay> results;  // 按桶序的结果
    std::vector<Pending> pending;     // [kBlock]
    std::vector<TiDetours> detours;   // [kBlock]
};

class MapLookahead {
public:
    // unroll_forced_nets：源端口没有 Arc、只能经自身 Net 离开（Z* 驱动端）
    // 且目标在短程表半径之外时，用该位置已解析的 Net（含 Block 跨越、
    // 边界裁剪）精确走第一跳，再从落点估计剩余部分。这样能计入“先被迫
    // 反向、再折回”时多穿越的 Gap Line。校准必须与运行期同一设置拟合。
    // verify_checksum 为假时不对载荷求校验和：调用方已核对过它的来源，
    // 例如嵌入镜像的帧校验和（decompress_image）。
    MapLookahead(std::span<const std::uint8_t> image,
                 const Architecture& architecture,
                 bool unroll_forced_nets = true, bool verify_checksum = true);

    [[nodiscard]] std::uint16_t local_cost(PortId from, PortId to) const;
    [[nodiscard]] std::uint16_t source_cost(PortId from,
                                            std::size_t wire) const;
    [[nodiscard]] std::uint16_t target_cost(PortId to) const;
    [[nodiscard]] std::uint16_t wire_cost(std::size_t wire, std::int32_t dx,
                                          std::int32_t dy) const;
    // A* 启发：约 (profile + line) * 5/6，不做校准。
    [[nodiscard]] TotalDelay estimate(const Architecture& architecture,
                                      Node from, Node to) const;
    // 基础剖面 + Line，不含校准；同点局部表命中时不含 Line。
    [[nodiscard]] TotalDelay estimate_base(const Architecture& architecture,
                                           Node from, Node to) const;
    // 对外估计接口：TI 表覆盖的端口对走 ti_estimate，其余为
    // profile + line + 校准修正。
    [[nodiscard]] TotalDelay estimate_delay(const Architecture& architecture,
                                            Node from, Node to) const;
    // 挂接平移不变精确表；tables 须活得比本对象久，nullptr 表示卸下。
    void attach_ti_tables(const TiTables* tables) noexcept {
        ti_tables_ = tables;
    }
    // 批处理的 TI 取数是否用 AVX2 内核（默认按 CPU 检测；结果与 SSE2 内核
    // 相同）。测试用 set_avx2(false) 比较两种内核。
    [[nodiscard]] bool avx2() const noexcept { return avx2_; }
    void set_avx2(bool enabled) noexcept {
        avx2_ = enabled && ti_cpu_has_avx2();
    }
    // 批处理时提前取入 estimate_delay 将访问的大表缓存行；不影响结果。
    void prefetch(const Architecture& architecture, Node from,
                  Node to) const noexcept;
    // 批量估计，delays[i] 与逐行 estimate_delay 逐字节相同（delays 至少
    // requests.size() 项）。挂接 TI 表时：
    //   - 按 From 端口分桶：同一桶只触及一个 From 平面及其偏移表，TLB
    //     与缓存装得下（无透明大页时尤其关键）；
    //   - 桶内按小批先算平面 / 偏移地址与 Line 并预取，再统一取数；
    //   - 借用驱动端表的到达端口 I_w 作 From（平移桶）与 To 是 I_w 的行
    //     （到达子桶，归约到驱动端 Z_w@Y）同样批处理；
    //   - 同一实例、平移后超出平面、不规则的到达格、表中缺失、非 TI 端口
    //     逐行交给 estimate_delay。
    void estimate_batch(const Architecture& architecture,
                        std::span<const RequestEndpoints> requests,
                        std::span<TotalDelay> delays,
                        EstimateScratch& scratch) const;
    // estimate_batch 的分桶由解析完成时用：buckets[b].rows() 按输入顺序存放
    // 桶 b 的行（划分为 request_buckets()），keys[i] 为第 i 行的桶；结果与
    // 逐行 estimate_delay 相同（delays 至少 keys.size() 项）。
    void estimate_buckets(const Architecture& architecture,
                          std::span<const RequestBucket> buckets,
                          std::span<const std::uint16_t> keys,
                          std::span<TotalDelay> delays,
                          EstimateScratch& scratch) const;
    // 与 estimate_batch 相同的分桶：TI From 序号各一个普通桶，To 是到达
    // 端口（驱动端是 TI To 端口）的行进同一 From 序号的到达子桶，其余行
    // （以及没有挂接 TI 表时的全部行）进回退桶。挂接或卸下 TI 表后要重新取。
    [[nodiscard]] RequestBucketMap request_buckets() const;
    // 位于 (x, y) 的实例沿 wire 的 Net 不落在名义位移上（被 Block 改变
    // 落点或在边界被移除）。坐标必须有实例。
    // 线 wire 所在不规则组的坐标位图（[y * W + x] 位），按组分开存放，
    // 批处理同一桶时只触及这一张小表；组数超过 32 时为 nullptr。
    [[nodiscard]] const std::uint64_t* irregular_cells(
        std::uint16_t wire) const noexcept {
        return irregular_grouped_
                   ? irregular_cells_.data() +
                         std::size_t{irregular_group_[wire]} * irregular_words_
                   : nullptr;
    }
    [[nodiscard]] bool irregular_first_hop(std::uint16_t x, std::uint16_t y,
                                           std::uint16_t wire) const noexcept {
        const std::size_t cell =
            static_cast<std::size_t>(y) * Architecture::kGridWidth + x;
        if (irregular_grouped_) {
            return ((irregular_mask_[cell] >> irregular_group_[wire]) & 1U) !=
                   0U;
        }
        const std::size_t bit = cell * wire_count_ + wire;
        return ((irregular_bits_[bit >> 6U] >> (bit & 63U)) & 1U) != 0U;
    }

    [[nodiscard]] std::uint32_t version() const noexcept {
        return profile_ ? kLookaheadVersion : kLookaheadSlimVersion;
    }
    // 镜像带剖面模型（v6；v7 瘦身镜像没有，estimate / estimate_base 不可用）。
    [[nodiscard]] bool has_profile() const noexcept { return profile_; }
    [[nodiscard]] std::size_t image_bytes() const noexcept {
        return image_.size();
    }
    [[nodiscard]] std::uint64_t fingerprint() const noexcept {
        return metadata_.architecture_fingerprint;
    }
    [[nodiscard]] std::size_t wire_count() const noexcept {
        return wire_count_;
    }
    [[nodiscard]] std::size_t maximum_reachable_wires() const noexcept {
        return maximum_reachable_wires_;
    }
    [[nodiscard]] std::span<const std::uint16_t> location_codes()
        const noexcept {
        return {location_codes_, instance_count_};
    }
    [[nodiscard]] std::span<const std::uint16_t> block_flags() const noexcept {
        return {block_flags_, block_count_};
    }

private:
    [[nodiscard]] std::uint16_t value(std::size_t index) const noexcept {
        return values_[index];
    }
    [[nodiscard]] std::int16_t signed_value(std::size_t index) const noexcept {
        return std::bit_cast<std::int16_t>(values_[index]);
    }
    [[nodiscard]] std::int16_t extra_or_zero(std::size_t offset,
                                             std::uint32_t key,
                                             std::size_t count) const noexcept {
        if (key >= count) {
            return 0;
        }
        const std::int16_t extra = signed_value(offset + key);
        return extra == kMissingCalibration ? 0 : extra;
    }
    [[nodiscard]] TotalDelay profile_cost(Node from, Node to,
                                          const QueryGeometry& geometry) const;
    // 不含校准的基础值（同点局部表命中的情况由调用方先处理）。
    [[nodiscard]] TotalDelay base_cost(const Architecture& architecture,
                                       Node from, Node to,
                                       const QueryGeometry& geometry) const;
    // 源端口平面：plane[coord] = min_w(source_cost + wire_map[w][coord])，
    // 与逐线循环结果完全相同，但每次查询只触及一条缓存行。首次使用时
    // 构建；无法用 uint16 表示时返回 nullptr，调用方退回逐线循环。
    [[nodiscard]] const std::uint16_t* source_plane(PortId port) const {
        const std::uint8_t state = plane_state_[port];
        if (state == kPlaneReady) {
            return plane_arena_ + static_cast<std::size_t>(port) * map_plane_;
        }
        return state == kPlaneUnavailable ? nullptr : build_source_plane(port);
    }
    const std::uint16_t* build_source_plane(PortId port) const;
    // 镜像中的位移表按行差分存储；第一次用到旧剖面时整体解码到自有
    // 缓冲（约 84 MB）。只走 TI 表的请求永远不会触发解码。
    [[nodiscard]] const std::uint16_t* decoded_wire_map() const {
        return wire_map_ != nullptr ? wire_map_ : decode_wire_map();
    }
    const std::uint16_t* decode_wire_map() const;
    [[nodiscard]] std::int32_t calibration_correction(
        Node from, Node to, const QueryGeometry& geometry) const;
    [[nodiscard]] TotalDelay finish_estimate(const Architecture& architecture,
                                             Node from, Node to, bool calibrate,
                                             bool conservative) const;
    // TI 表估计：T(+Block 修正) + Line；Z* 源端口按第一跳展开 Line，
    // 被 Block 改变落点的第一跳按已解析 Net 精确走。不可用时返回
    // TiTables::kUnreachable，由调用方退回剖面模型。
    [[nodiscard]] TotalDelay ti_estimate(const Architecture& architecture,
                                         Node from, Node to, std::size_t source,
                                         std::size_t target) const;
    // To 端口只能经一条线的 Net 到达（I_w，没有 Arc 入边）：到它的延时
    // 等于到某个落在 to 的 Net 起点 Z_w@Y 的延时加这条 Net 的延时，取
    // estimate_delay(from, Z_w@Y) + Net 延时的最小值（名义起点与被 Block
    // 改变落点的起点）。没有这样的起点时返回 TiTables::kUnreachable。
    [[nodiscard]] TotalDelay arrival_estimate(const Architecture& architecture,
                                              Node from, Node to) const;
    // 没有剖面模型（v7 镜像）时的估计：TI 表，否则按 From 的 Arc 出边
    // 展开一步再查 TI 表（精确归约）；都不可用时为 TiTables::kUnreachable。
    [[nodiscard]] TotalDelay reduced_estimate(const Architecture& architecture,
                                              Node from, Node to) const;
    // estimate_delay 在没有剖面模型时的最后一步：reduced_estimate，不可达
    // 的端口对返回单调 Line。
    [[nodiscard]] TotalDelay fallback_estimate(const Architecture& architecture,
                                               Node from, Node to) const;
    // 批处理里交给逐行路径的一行（estimate_delay；不内联，热循环不必为
    // 少见的逐行分支分配寄存器）。
    [[gnu::noinline]] TotalDelay estimate_row(
        const Architecture& architecture,
        const RequestEndpoints& request) const;
    // 一个桶的行（同一 From 序号的普通桶或到达子桶，或回退桶），结果按桶内
    // 顺序写入 results。
    void estimate_bucket(const Architecture& architecture, std::size_t bucket,
                         std::span<const RequestEndpoints> rows,
                         TotalDelay* results, EstimateScratch& scratch) const;
    // estimate_bucket 的 TI 快路径（ti_batch_rows.inc）：SSE2 版与 AVX2 版
    // 是同一段代码，AVX2 版在 target("avx2") 区段内编译（只能在支持 AVX2
    // 的 CPU 上调用）。source 为 From 序号，rotated 为它的表是否带 lane
    // 轮换，arrival 为到达子桶（To 是到达端口 I_w）。
    void estimate_ti_rows_sse2(const Architecture& architecture,
                               std::size_t source, bool rotated, bool arrival,
                               std::span<const RequestEndpoints> rows,
                               TotalDelay* results,
                               EstimateScratch& scratch) const;
    void estimate_ti_rows_avx2(const Architecture& architecture,
                               std::size_t source, bool rotated, bool arrival,
                               std::span<const RequestEndpoints> rows,
                               TotalDelay* results,
                               EstimateScratch& scratch) const;
    // 普通桶 source_count() + 1 个（最后一个是回退桶），到达子桶同样多。
    [[nodiscard]] std::size_t request_buckets_count() const noexcept {
        return ti_tables_ == nullptr ? 1U
                                     : 2U * (ti_tables_->source_count() + 1U);
    }

    std::span<const std::uint8_t> image_;
    std::span<const std::uint8_t> payload_;
    LookaheadMetadata metadata_;
    const std::uint16_t* values_{};  // payload 按 uint16 解释
    std::size_t wire_ports_offset_{};
    std::size_t source_offset_{};
    std::size_t target_offset_{};
    std::size_t local_offset_{};
    std::size_t map_offset_{};
    std::size_t pair_correction_offset_{};
    std::size_t direction_correction_offset_{};
    std::size_t distance_correction_offset_{};
    std::size_t location_correction_offset_{};
    std::size_t obstacle_correction_offset_{};
    std::size_t shape_correction_offset_{};
    std::size_t shape_mod_correction_offset_{};
    std::int32_t dx_min_{};
    std::int32_t dy_min_{};
    std::size_t map_width_{};
    std::size_t map_plane_{};
    std::size_t wire_count_{};
    std::size_t port_count_{};
    std::size_t instance_count_{};
    std::size_t block_count_{};
    std::size_t short_class_count_{};
    std::size_t maximum_reachable_wires_{};
    const std::uint16_t* encoded_wire_map_{};  // [wire][coord]，行差分
    mutable ImageBuffer wire_map_storage_;
    mutable const std::uint16_t* wire_map_{};  // 解码后；未解码时为空
    const std::uint16_t* reachable_offsets_{};
    const std::uint16_t* reachable_entries_{};
    const std::uint16_t* target_class_{};
    const std::uint16_t* short_map_{};
    const std::uint16_t* location_codes_{};
    const std::uint16_t* block_flags_{};

    // 平面缓存：按端口惰性构建，只在单线程 estimate/离线工具中使用。
    static constexpr std::uint8_t kPlaneUnbuilt = 0;
    static constexpr std::uint8_t kPlaneReady = 1;
    static constexpr std::uint8_t kPlaneUnavailable = 2;
    mutable ImageBuffer plane_storage_;
    mutable std::uint16_t* plane_arena_{};
    mutable std::vector<std::uint8_t> plane_state_;

    static constexpr std::uint16_t kNoForcedWire = 0xFFFFU;
    // [port] -> 只能经自身 Net 离开时的线型，否则 kNoForcedWire。
    // forced_wire_ 只在开启展开时填写（剖面模型用）；exit_wire_ 总是填写
    // （TI 路径总是展开第一跳）。
    std::vector<std::uint16_t> forced_wire_;
    std::vector<std::uint16_t> exit_wire_;
    // [port] -> 唯一的入边是这条线的 Net（没有 Arc 入边）时的线型，否则
    // kNoForcedWire（见 arrival_estimate）。
    std::vector<std::uint16_t> arrival_wire_;
    // 落点不在名义位移上的已解析 Net，按 (落点实例, 线) 排序：
    // 落点 << 32 | 线 << 16 | 起点实例。
    std::vector<std::uint64_t> shifted_arrivals_;
    // 到达子桶的归约（arrival_estimate 的名义分支）：[port] -> 驱动端口
    // Z_w、名义位移与规则位图的组（只对 arrival_wire_ 有值的端口有意义）。
    struct ArrivalTarget {
        PortId driver{kInvalidPortId};
        std::int16_t dx{};
        std::int16_t dy{};
        std::uint16_t group{};
    };
    std::vector<ArrivalTarget> arrival_targets_;
    // [group][(y * W + x) / 64]：落在 (x, y) 的这条线的 Net 只有名义起点
    // 一条（起点在网格内、有实例），且已解析延时等于 line(起点, 落点) 时
    // 置位；位图完全相同的线共用一组。
    std::vector<std::uint64_t> arrival_regular_;
    std::size_t arrival_words_{};
    const TiTables* ti_tables_{};
    bool avx2_{ti_cpu_has_avx2()};
    // 镜像带剖面模型（v6）；v7 瘦身镜像为假，回退走 fallback_estimate。
    bool profile_{true};
    // [inst] -> 位置编码的稠密编号；endpoint_correction_[from*n + to] 为
    // 位置修正 + 障碍修正之和（与逐项查表结果相同）。
    std::vector<std::uint16_t> location_class_;
    std::size_t location_class_count_{};
    std::vector<std::int32_t> endpoint_correction_;
    std::vector<std::int16_t> wire_dx_;  // [wire] 模板名义位移
    std::vector<std::int16_t> wire_dy_;
    // 不规则第一跳（见 irregular_first_hop）：在所有实例上不规则模式完全
    // 相同的线归为一组（本架构按名义位移分成 16 组），每个坐标存一个 32 位
    // 组掩码（264 KB）。组数超过 32 时退回按坐标 × 线的位图。
    bool irregular_grouped_{};
    std::vector<std::uint8_t> irregular_group_;   // [wire]
    std::vector<std::uint32_t> irregular_mask_;   // [y * W + x]
    std::vector<std::uint64_t> irregular_cells_;  // [group][(y * W + x) / 64]
    std::size_t irregular_words_{};
    std::vector<std::uint64_t> irregular_bits_;  // [(y * W + x) * wire + wire]
    // 同时建 shifted_arrivals_ 与到达子桶的 arrival_targets_ /
    // arrival_regular_。
    void build_irregular_first_hops(const Architecture& architecture);
    // 只在短程表半径之外展开第一跳：半径内短程表本身更准（验证集实测）。
    std::int32_t unroll_min_distance_{kShortLookaheadRadius + 1};
};

inline std::uint16_t MapLookahead::local_cost(PortId from, PortId to) const {
    return value(local_offset_ + static_cast<std::size_t>(from) * port_count_ +
                 to);
}

inline std::uint16_t MapLookahead::source_cost(PortId from,
                                               std::size_t wire) const {
    return value(source_offset_ + static_cast<std::size_t>(from) * wire_count_ +
                 wire);
}

inline std::uint16_t MapLookahead::target_cost(PortId to) const {
    return value(target_offset_ + to);
}

inline std::uint16_t MapLookahead::wire_cost(std::size_t wire, std::int32_t dx,
                                             std::int32_t dy) const {
    if (wire >= wire_count_ || dx < dx_min_ || dx > metadata_.dx_max ||
        dy < dy_min_ || dy > metadata_.dy_max) {
        return kMissingLookahead;
    }
    const std::size_t coordinate =
        static_cast<std::size_t>(dy - dy_min_) * map_width_ +
        static_cast<std::size_t>(dx - dx_min_);
    return decoded_wire_map()[wire * map_plane_ + coordinate];
}

inline TotalDelay MapLookahead::profile_cost(
    Node from, Node to, const QueryGeometry& geometry) const {
    if (geometry.dx == 0 && geometry.dy == 0) {
        const std::uint16_t local = local_cost(from.port, to.port);
        if (local != kMissingLookahead) {
            return local;
        }
    }
    const std::uint32_t begin = reachable_offsets_[from.port];
    const std::uint32_t end = reachable_offsets_[from.port + 1U];
    const std::uint16_t klass = target_class_[to.port];
    if (short_map_ != nullptr && klass != kMissingLookahead &&
        short_lookahead_range(geometry.dx, geometry.dy)) {
        const std::size_t short_coordinate =
            short_lookahead_coordinate(geometry.dx, geometry.dy);
        const std::uint16_t* column =
            short_map_ +
            (static_cast<std::size_t>(klass) * kShortLookaheadPlane +
             short_coordinate) *
                wire_count_;
        TotalDelay best = std::numeric_limits<TotalDelay>::max();
        for (std::uint32_t index = begin; index < end; ++index) {
            const std::uint16_t wire = reachable_entries_[index * 2U];
            const std::uint16_t cost = reachable_entries_[index * 2U + 1U];
            const std::uint16_t body = column[wire];
            if (body == kMissingLookahead) {
                continue;
            }
            best = std::min<TotalDelay>(best,
                                        static_cast<TotalDelay>(cost) + body);
        }
        return best == std::numeric_limits<TotalDelay>::max() ? 0U : best;
    }

    const std::uint16_t target_tail = target_cost(to.port);
    if (target_tail == kMissingLookahead) {
        return 0U;
    }
    if (const std::uint16_t* plane = source_plane(from.port)) {
        const std::uint16_t body = plane[geometry.coordinate];
        return body == kMissingLookahead
                   ? 0U
                   : static_cast<TotalDelay>(body) + target_tail;
    }
    // 平面不可用（和溢出 uint16）时逐线计算；wire 主序表按线跨步读取。
    const std::uint16_t* const wire_map = decoded_wire_map();
    TotalDelay best = std::numeric_limits<TotalDelay>::max();
    for (std::uint32_t index = begin; index < end; ++index) {
        const std::uint16_t wire = reachable_entries_[index * 2U];
        const std::uint16_t cost = reachable_entries_[index * 2U + 1U];
        const std::uint16_t body =
            wire_map[static_cast<std::size_t>(wire) * map_plane_ +
                     geometry.coordinate];
        if (body == kMissingLookahead) {
            continue;
        }
        best = std::min<TotalDelay>(
            best, static_cast<TotalDelay>(cost) + body + target_tail);
    }
    return best == std::numeric_limits<TotalDelay>::max() ? 0U : best;
}

inline std::int32_t MapLookahead::calibration_correction(
    Node from, Node to, const QueryGeometry& geometry) const {
    const std::size_t pair = static_cast<std::size_t>(from.port) * port_count_ +
                             static_cast<std::size_t>(to.port);
    const std::size_t directed =
        pair * kCalibrationDirectionCount + geometry.direction;
    std::int32_t value = 0;
    const std::int16_t distance_value = signed_value(
        distance_correction_offset_ +
        distance_calibration_slot(pair, geometry.direction, geometry.bucket));
    if (distance_value != kMissingCalibration) {
        value = distance_value;
    } else {
        const std::int16_t direction_value =
            signed_value(direction_correction_offset_ + directed);
        if (direction_value != kMissingCalibration) {
            value = direction_value;
        } else {
            const std::int16_t pair_value =
                signed_value(pair_correction_offset_ + pair);
            value = pair_value == kMissingCalibration ? 0 : pair_value;
        }
    }

    // 位置与障碍修正只取决于两端的位置编码：查预先合并的小表。
    value += endpoint_correction_[static_cast<std::size_t>(
                                      location_class_[from.inst]) *
                                      location_class_count_ +
                                  location_class_[to.inst]];
    value += extra_or_zero(shape_correction_offset_,
                           shape_calibration_key(geometry.dx, geometry.dy),
                           kShapeTableSize);
    value += extra_or_zero(shape_mod_correction_offset_,
                           shape_mod_calibration_key(geometry.dx, geometry.dy),
                           kShapeModuloTableSize);
    return value;
}

inline TotalDelay MapLookahead::base_cost(const Architecture& architecture,
                                          Node from, Node to,
                                          const QueryGeometry& geometry) const {
    const std::uint16_t wire = forced_wire_[from.port];
    GraphEdge net;
    if (wire == kNoForcedWire ||
        std::max(std::abs(geometry.dx), std::abs(geometry.dy)) <
            unroll_min_distance_) {
        // 普通源端口或短程：剖面 + 单调路径的 Gap Line。
    } else if (!irregular_first_hop(geometry.from_x, geometry.from_y, wire)) {
        // 名义 Net：源平面本来就以这条线为第一跳，只需把单调假设下的
        // line(from,to) 换成 line(from,落点) + line(落点,to)，补上被迫
        // 越过目标再折回时多穿越的 Gap Line。
        const auto landing_x = static_cast<std::uint16_t>(
            static_cast<int>(geometry.from_x) + wire_dx_[wire]);
        const auto landing_y = static_cast<std::uint16_t>(
            static_cast<int>(geometry.from_y) + wire_dy_[wire]);
        return profile_cost(from, to, geometry) +
               architecture.line_delay_unchecked(
                   geometry.from_x, geometry.from_y, landing_x, landing_y) +
               architecture.line_delay_unchecked(landing_x, landing_y,
                                                 geometry.to_x, geometry.to_y);
    } else if (architecture.resolved_net(from, net)) {
        // 非名义 Net（Block 改变了落点）：按已解析 Net 精确走第一跳，
        // Net 延时已含它自身穿越的 Gap Line / Block。
        const Node landing = net.to;
        if (landing == to) {
            return net.delay;
        }
        const QueryGeometry rest =
            make_query_geometry(architecture, landing, to);
        if (rest.dx == 0 && rest.dy == 0) {
            const std::uint16_t local = local_cost(landing.port, to.port);
            if (local != kMissingLookahead) {
                return static_cast<TotalDelay>(net.delay) + local;
            }
        }
        return static_cast<TotalDelay>(net.delay) +
               profile_cost(landing, to, rest) +
               architecture.line_delay_unchecked(rest.from_x, rest.from_y,
                                                 rest.to_x, rest.to_y);
    }
    return profile_cost(from, to, geometry) +
           architecture.line_delay_unchecked(geometry.from_x, geometry.from_y,
                                             geometry.to_x, geometry.to_y);
}

inline TotalDelay MapLookahead::finish_estimate(
    const Architecture& architecture, Node from, Node to, bool calibrate,
    bool conservative) const {
    if (from == to) {
        return 0U;
    }
    const QueryGeometry geometry = make_query_geometry(architecture, from, to);
    if (geometry.dx == 0 && geometry.dy == 0) {
        const std::uint16_t local = local_cost(from.port, to.port);
        if (local != kMissingLookahead) {
            return local;
        }
    }
    std::int64_t combined = base_cost(architecture, from, to, geometry);
    if (calibrate) {
        combined += calibration_correction(from, to, geometry);
    }
    if (combined <= 0) {
        return 0U;
    }
    TotalDelay bounded = combined > std::numeric_limits<TotalDelay>::max()
                             ? std::numeric_limits<TotalDelay>::max()
                             : static_cast<TotalDelay>(combined);
    if (conservative) {
        bounded = static_cast<TotalDelay>(
            (static_cast<std::uint64_t>(bounded) * 5U) / 6U);
    }
    return bounded;
}

inline TotalDelay MapLookahead::ti_estimate(const Architecture& architecture,
                                            Node from, Node to,
                                            std::size_t source,
                                            std::size_t target) const {
    if (from == to) {
        return 0U;
    }
    const std::uint16_t from_x = architecture.x_of(from.inst);
    const std::uint16_t from_y = architecture.y_of(from.inst);
    const std::uint16_t to_x = architecture.x_of(to.inst);
    const std::uint16_t to_y = architecture.y_of(to.inst);
    if (from.inst == to.inst) {
        const std::uint16_t local = local_cost(from.port, to.port);
        if (local != kMissingLookahead) {
            return local;
        }
    }
    const std::uint16_t wire = exit_wire_[from.port];
    if (wire == kNoForcedWire || ti_tables_->shifted(source)) {
        // 普通源端口：T 已含第一段 Arc，Line 按单调路径计。借用驱动端表的
        // 到达端口 I_w 查平移后的位移。
        return ti_tables_->blocked_cost(
            source, target, from_x, from_y, to_x, to_y,
            ti_tables_->shift_x(source), ti_tables_->shift_y(source),
            architecture.line_delay_unchecked(from_x, from_y, to_x, to_y));
    }
    if (!irregular_first_hop(from_x, from_y, wire)) {
        // 名义第一跳：T 以这条 Net 为第一跳；Line 经落点展开，补上被迫
        // 越过目标再折回时多穿越的 Gap Line。
        const auto landing_x = static_cast<std::uint16_t>(
            static_cast<int>(from_x) + wire_dx_[wire]);
        const auto landing_y = static_cast<std::uint16_t>(
            static_cast<int>(from_y) + wire_dy_[wire]);
        return ti_tables_->blocked_cost(
            source, target, from_x, from_y, to_x, to_y, 0, 0,
            architecture.line_delay_unchecked(from_x, from_y, landing_x,
                                              landing_y) +
                architecture.line_delay_unchecked(landing_x, landing_y, to_x,
                                                  to_y));
    }
    // Block 改变了第一跳落点：Net 延时已含它穿越的 Line / Block；剩余部分
    // 用源端口平面平移名义位移后查表（等价于从落点的到达端口出发）。
    GraphEdge net;
    if (!architecture.resolved_net(from, net)) {
        return TiTables::kUnreachable;
    }
    if (net.to == to) {
        return net.delay;
    }
    if (net.to.inst == to.inst) {
        const std::uint16_t local = local_cost(net.to.port, to.port);
        if (local != kMissingLookahead) {
            return static_cast<TotalDelay>(net.delay) + local;
        }
    }
    const std::uint16_t landing_x = architecture.x_of(net.to.inst);
    const std::uint16_t landing_y = architecture.y_of(net.to.inst);
    const TotalDelay body = ti_tables_->blocked_cost(
        source, target, landing_x, landing_y, to_x, to_y, wire_dx_[wire],
        wire_dy_[wire],
        architecture.line_delay_unchecked(landing_x, landing_y, to_x, to_y));
    return body == TiTables::kUnreachable
               ? body
               : static_cast<TotalDelay>(net.delay) + body;
}

inline TotalDelay MapLookahead::estimate_delay(const Architecture& architecture,
                                               Node from, Node to) const {
    if (ti_tables_ != nullptr) {
        const std::uint16_t source = ti_tables_->from_index(from.port);
        const std::uint16_t target = ti_tables_->to_index(to.port);
        if (source != TiTables::kNoIndex && target != TiTables::kNoIndex) {
            const TotalDelay delay =
                ti_estimate(architecture, from, to, source, target);
            if (delay != TiTables::kUnreachable) {
                return delay;
            }
        }
    }
    if (arrival_wire_[to.port] != kNoForcedWire && from != to) {
        const TotalDelay delay = arrival_estimate(architecture, from, to);
        if (delay != TiTables::kUnreachable) {
            return delay;
        }
    }
    if (!profile_) {
        return fallback_estimate(architecture, from, to);
    }
    return finish_estimate(architecture, from, to, true, false);
}

inline void MapLookahead::prefetch(const Architecture& architecture, Node from,
                                   Node to) const noexcept {
    if (ti_tables_ != nullptr) {
        const std::uint16_t source = ti_tables_->from_index(from.port);
        const std::uint16_t target = ti_tables_->to_index(to.port);
        if (source != TiTables::kNoIndex && target != TiTables::kNoIndex) {
            // 不规则第一跳会平移查表位置，较少见，不为它预取。
            ti_tables_->prefetch(source, target,
                                 static_cast<int>(architecture.x_of(to.inst)) -
                                     architecture.x_of(from.inst),
                                 static_cast<int>(architecture.y_of(to.inst)) -
                                     architecture.y_of(from.inst));
            return;
        }
    }
    const QueryGeometry geometry = make_query_geometry(architecture, from, to);
    // 非名义第一跳与逐线回退路径都很少触发，不为它们预取。
    if (plane_state_[from.port] == kPlaneReady) {
        __builtin_prefetch(plane_arena_ +
                           static_cast<std::size_t>(from.port) * map_plane_ +
                           geometry.coordinate);
    }
    const std::size_t pair = static_cast<std::size_t>(from.port) * port_count_ +
                             static_cast<std::size_t>(to.port);
    __builtin_prefetch(
        values_ + distance_correction_offset_ +
        distance_calibration_slot(pair, geometry.direction, geometry.bucket));
}

inline TotalDelay MapLookahead::estimate_base(const Architecture& architecture,
                                              Node from, Node to) const {
    if (!profile_) {
        throw std::logic_error("lookahead image has no profile model");
    }
    return finish_estimate(architecture, from, to, false, false);
}

inline TotalDelay MapLookahead::estimate(const Architecture& architecture,
                                         Node from, Node to) const {
    if (!profile_) {
        throw std::logic_error("lookahead image has no profile model");
    }
    return finish_estimate(architecture, from, to, false, true);
}

}  // namespace vtr_exact
