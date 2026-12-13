#include "vtr_exact/lookahead.hpp"

// 校验并映射 router_lookahead.bin：解析头、划定表偏移，直接引用镜像布局；
// 按需为源端口合成平面缓存。

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>

namespace vtr_exact {
namespace {

// 批处理里的顺序流（桶内的行与结果、取回时的桶号 / 结果 / 延时）在与其他
// 进程争用内存带宽时硬件预取跟不上，软件预取提前量（本机 3 个带宽陪跑下
// 估计阶段约 −6 ns/行，单独运行不变）：桶内提前 2 个小批，取回时各桶的结果
// 流提前 16 项、桶号提前 512 行、延时提前 256 行。
constexpr std::size_t kPrefetchBlocks = 2;
constexpr std::size_t kGatherResultAhead = 16;
constexpr std::size_t kGatherKeyAhead = 512;
constexpr std::size_t kGatherDelayAhead = 256;

// 预取 [begin, begin + bytes) 的每条缓存行；write 为真时按写入预取。
template <bool kWrite>
inline void prefetch_lines(const void* begin, std::size_t bytes) noexcept {
    const auto first = reinterpret_cast<std::uintptr_t>(begin);
    for (std::size_t offset = 0; offset < bytes; offset += 64U) {
        __builtin_prefetch(reinterpret_cast<const void*>(first + offset),
                           kWrite ? 1 : 0);
    }
}

// 按输入顺序从各桶的游标取回桶序结果（cursors 为各桶起点，调用后为终点）。
void gather_results(std::span<const std::uint16_t> keys, std::uint32_t* cursors,
                    const TotalDelay* results, TotalDelay* delays) noexcept {
    const std::size_t count = keys.size();
    const std::uint16_t* const key = keys.data();
    const std::size_t ahead =
        count > kGatherKeyAhead ? count - kGatherKeyAhead : 0U;
    for (std::size_t index = 0; index < count; ++index) {
        const std::uint32_t position = cursors[key[index]]++;
        __builtin_prefetch(results + position + kGatherResultAhead);
        if (index < ahead) {
            __builtin_prefetch(key + index + kGatherKeyAhead);
            __builtin_prefetch(delays + index + kGatherDelayAhead, 1);
        }
        delays[index] = results[position];
    }
}

[[nodiscard]] std::uint32_t read_u32(std::span<const std::uint8_t> bytes,
                                     std::size_t offset) {
    if (offset + 4U > bytes.size()) {
        throw DataError("truncated lookahead header");
    }
    std::uint32_t result = 0;
    for (unsigned byte = 0; byte < 4U; ++byte) {
        result |= static_cast<std::uint32_t>(bytes[offset + byte])
                  << (byte * 8U);
    }
    return result;
}

[[nodiscard]] std::uint64_t read_u64(std::span<const std::uint8_t> bytes,
                                     std::size_t offset) {
    if (offset + 8U > bytes.size()) {
        throw DataError("truncated lookahead header");
    }
    std::uint64_t result = 0;
    for (unsigned byte = 0; byte < 8U; ++byte) {
        result |= static_cast<std::uint64_t>(bytes[offset + byte])
                  << (byte * 8U);
    }
    return result;
}

[[nodiscard]] std::int32_t as_signed(std::uint32_t value) {
    return std::bit_cast<std::int32_t>(value);
}

}  // namespace

MapLookahead::MapLookahead(std::span<const std::uint8_t> image,
                           const Architecture& architecture,
                           bool unroll_forced_nets, bool verify_checksum)
    : image_(image) {
    if (image.size() < kLookaheadHeaderBytes ||
        !std::equal(kLookaheadMagic.begin(), kLookaheadMagic.end(),
                    image.begin())) {
        throw DataError("embedded lookahead has an invalid magic value");
    }
    const std::uint32_t version = read_u32(image, 8);
    const std::uint32_t header_bytes = read_u32(image, 12);
    if ((version != kLookaheadVersion && version != kLookaheadSlimVersion) ||
        header_bytes != kLookaheadHeaderBytes) {
        throw DataError("embedded lookahead format version is unsupported");
    }
    // v7 的瘦身镜像没有位移表与端口对 / 方向 / 距离校准表（剖面模型）。
    profile_ = version == kLookaheadVersion;
    metadata_.grid_width = read_u32(image, 16);
    metadata_.grid_height = read_u32(image, 20);
    metadata_.port_count = read_u32(image, 24);
    metadata_.wire_count = read_u32(image, 28);
    metadata_.dx_min = as_signed(read_u32(image, 32));
    metadata_.dx_max = as_signed(read_u32(image, 36));
    metadata_.dy_min = as_signed(read_u32(image, 40));
    metadata_.dy_max = as_signed(read_u32(image, 44));
    metadata_.architecture_fingerprint = read_u64(image, 48);
    metadata_.payload_bytes = read_u64(image, 56);
    metadata_.payload_checksum = read_u64(image, 64);
    metadata_.short_class_count = read_u32(image, 72);
    metadata_.instance_count = read_u32(image, 76);
    if (metadata_.grid_width != Architecture::kGridWidth ||
        metadata_.grid_height != Architecture::kGridHeight ||
        metadata_.port_count != architecture.port_count() ||
        metadata_.wire_count != architecture.net_count() ||
        metadata_.instance_count != architecture.instance_count() ||
        metadata_.dx_min !=
            -static_cast<std::int32_t>(Architecture::kGridWidth) + 1 ||
        metadata_.dx_max !=
            static_cast<std::int32_t>(Architecture::kGridWidth) - 1 ||
        metadata_.dy_min !=
            -static_cast<std::int32_t>(Architecture::kGridHeight) + 1 ||
        metadata_.dy_max !=
            static_cast<std::int32_t>(Architecture::kGridHeight) - 1) {
        throw DataError("lookahead dimensions do not match the architecture");
    }
    if (metadata_.architecture_fingerprint != architecture.fingerprint()) {
        throw DataError(
            "architecture fingerprint differs from embedded lookahead; "
            "rebuild the solver");
    }
    if (metadata_.payload_bytes != image.size() - kLookaheadHeaderBytes) {
        throw DataError("embedded lookahead payload size is invalid");
    }
    payload_ = image.subspan(kLookaheadHeaderBytes);
    if (verify_checksum &&
        lookahead_checksum(payload_) != metadata_.payload_checksum) {
        throw DataError("embedded lookahead payload checksum failed");
    }
    if (payload_.size() % sizeof(std::uint16_t) != 0 ||
        (reinterpret_cast<std::uintptr_t>(payload_.data()) %
         alignof(std::uint16_t)) != 0) {
        throw DataError("embedded lookahead payload is not uint16 aligned");
    }

    port_count_ = metadata_.port_count;
    wire_count_ = metadata_.wire_count;
    instance_count_ = metadata_.instance_count;
    short_class_count_ = metadata_.short_class_count;
    dx_min_ = metadata_.dx_min;
    dy_min_ = metadata_.dy_min;
    map_width_ =
        static_cast<std::size_t>(metadata_.dx_max - metadata_.dx_min + 1);
    map_plane_ = map_width_ * static_cast<std::size_t>(metadata_.dy_max -
                                                       metadata_.dy_min + 1);
    values_ = reinterpret_cast<const std::uint16_t*>(payload_.data());
    const std::size_t payload_values = payload_.size() / sizeof(std::uint16_t);

    // 载荷布局（uint16 单元）：
    // wire_ports | source[port×wire] | target[port] | local[port×port] |
    // map[wire×plane] | target_class[port] | short[class×plane×wire] |
    // reachable_offsets[port+1] | reachable_entries[2×n] |
    // location_codes[inst] | block_count | block_flags[n] |
    // pair | direction | distance | location | obstacle | shape | shape_mod
    // （v7 的 map、pair、direction、distance 长度为 0）。
    const std::size_t profile_scale = profile_ ? 1U : 0U;
    wire_ports_offset_ = 0;
    source_offset_ = wire_ports_offset_ + wire_count_;
    target_offset_ = source_offset_ + port_count_ * wire_count_;
    local_offset_ = target_offset_ + port_count_;
    map_offset_ = local_offset_ + port_count_ * port_count_;
    const std::size_t target_class_offset =
        map_offset_ + map_plane_ * wire_count_ * profile_scale;
    const std::size_t short_map_offset = target_class_offset + port_count_;
    if (short_class_count_ > port_count_) {
        throw DataError("lookahead short-class count is invalid");
    }
    const std::size_t reachable_offset_table =
        short_map_offset +
        short_class_count_ * kShortLookaheadPlane * wire_count_;
    if (reachable_offset_table + port_count_ + 1U > payload_values) {
        throw DataError("embedded lookahead payload layout is invalid");
    }
    reachable_offsets_ = values_ + reachable_offset_table;
    if (reachable_offsets_[0] != 0) {
        throw DataError("lookahead reachable-wire offsets are invalid");
    }
    for (std::size_t port = 0; port < port_count_; ++port) {
        if (reachable_offsets_[port] > reachable_offsets_[port + 1U]) {
            throw DataError("lookahead reachable-wire offsets are invalid");
        }
        maximum_reachable_wires_ = std::max<std::size_t>(
            maximum_reachable_wires_,
            reachable_offsets_[port + 1U] - reachable_offsets_[port]);
    }
    const std::size_t reachable_count = reachable_offsets_[port_count_];
    const std::size_t reachable_entries =
        reachable_offset_table + port_count_ + 1U + reachable_count * 2U;
    const std::size_t location_offset = reachable_entries;
    const std::size_t block_count_offset = location_offset + instance_count_;
    if (block_count_offset >= payload_values) {
        throw DataError("embedded lookahead payload layout is invalid");
    }
    block_count_ = values_[block_count_offset];
    if (block_count_ > kLocationNoBlock) {
        throw DataError("lookahead block count exceeds the location encoding");
    }
    const std::size_t block_flags_offset = block_count_offset + 1U;
    const std::size_t calibration_offset = block_flags_offset + block_count_;
    pair_correction_offset_ = calibration_offset;
    direction_correction_offset_ =
        pair_correction_offset_ + port_count_ * port_count_ * profile_scale;
    distance_correction_offset_ =
        direction_correction_offset_ +
        port_count_ * port_count_ * kCalibrationDirectionCount * profile_scale;
    location_correction_offset_ =
        distance_correction_offset_ +
        port_count_ * port_count_ * kCalibrationDirectionCount *
            kCalibrationDistanceBucketCount * profile_scale;
    obstacle_correction_offset_ =
        location_correction_offset_ + kLocationTableSize;
    shape_correction_offset_ = obstacle_correction_offset_ + kObstacleTableSize;
    shape_mod_correction_offset_ = shape_correction_offset_ + kShapeTableSize;
    const std::size_t expected_values =
        shape_mod_correction_offset_ + kShapeModuloTableSize;
    if (expected_values != payload_values) {
        throw DataError("embedded lookahead payload layout is invalid");
    }
    for (std::size_t wire = 0; wire < wire_count_; ++wire) {
        if (value(wire_ports_offset_ + wire) !=
            architecture.nets()[wire].from) {
            throw DataError("lookahead wire-port order is invalid");
        }
    }

    encoded_wire_map_ = profile_ ? values_ + map_offset_ : nullptr;
    plane_state_.assign(port_count_,
                        profile_ ? kPlaneUnbuilt : kPlaneUnavailable);
    exit_wire_.assign(port_count_, kNoForcedWire);
    for (std::size_t port = 0; port < port_count_; ++port) {
        const auto id = static_cast<PortId>(port);
        const auto wire = architecture.net_index(id);
        if (architecture.outgoing_arcs(id).empty() && wire.has_value()) {
            exit_wire_[port] = *wire;
        }
    }
    forced_wire_ = unroll_forced_nets
                       ? exit_wire_
                       : std::vector<std::uint16_t>(port_count_, kNoForcedWire);
    const auto nets = architecture.nets();
    wire_dx_.resize(wire_count_);
    wire_dy_.resize(wire_count_);
    for (std::size_t wire = 0; wire < wire_count_; ++wire) {
        wire_dx_[wire] = nets[wire].delta_x;
        wire_dy_[wire] = nets[wire].delta_y;
    }
    arrival_wire_.assign(port_count_, kNoForcedWire);
    {
        std::vector<std::uint32_t> arrivals(port_count_, 0U);
        for (std::size_t wire = 0; wire < wire_count_; ++wire) {
            ++arrivals[nets[wire].to];
        }
        for (std::size_t wire = 0; wire < wire_count_; ++wire) {
            const PortId port = nets[wire].to;
            if (arrivals[port] == 1U &&
                architecture.incoming_arcs(port).empty()) {
                arrival_wire_[port] = static_cast<std::uint16_t>(wire);
            }
        }
    }
    build_irregular_first_hops(architecture);
    target_class_ = values_ + target_class_offset;
    short_map_ = short_class_count_ == 0 ? nullptr : values_ + short_map_offset;
    reachable_entries_ = values_ + reachable_offset_table + port_count_ + 1U;
    location_codes_ = values_ + location_offset;
    block_flags_ = values_ + block_flags_offset;
    {
        std::vector<std::uint16_t> codes;
        location_class_.resize(instance_count_);
        std::vector<std::int32_t> code_class(
            std::size_t{std::numeric_limits<std::uint16_t>::max()} + 1U, -1);
        for (std::size_t inst = 0; inst < instance_count_; ++inst) {
            std::int32_t& klass = code_class[location_codes_[inst]];
            if (klass < 0) {
                klass = static_cast<std::int32_t>(codes.size());
                codes.push_back(location_codes_[inst]);
            }
            location_class_[inst] = static_cast<std::uint16_t>(klass);
        }
        location_class_count_ = codes.size();
        endpoint_correction_.resize(location_class_count_ *
                                    location_class_count_);
        for (std::size_t from = 0; from < location_class_count_; ++from) {
            for (std::size_t to = 0; to < location_class_count_; ++to) {
                endpoint_correction_[from * location_class_count_ + to] =
                    std::int32_t{extra_or_zero(
                        location_correction_offset_,
                        location_calibration_key(codes[from], codes[to]),
                        kLocationTableSize)} +
                    extra_or_zero(
                        obstacle_correction_offset_,
                        obstacle_calibration_key(codes[from], codes[to],
                                                 {block_flags_, block_count_}),
                        kObstacleTableSize);
            }
        }
    }

    for (std::size_t port = 0; port < port_count_; ++port) {
        const std::uint16_t klass = target_class_[port];
        if (klass != kMissingLookahead && klass >= short_class_count_) {
            throw DataError("lookahead target class is out of range");
        }
        const std::uint32_t begin = reachable_offsets_[port];
        const std::uint32_t end = reachable_offsets_[port + 1U];
        for (std::uint32_t index = begin; index < end; ++index) {
            const std::uint16_t wire = reachable_entries_[index * 2U];
            const std::uint16_t cost = reachable_entries_[index * 2U + 1U];
            if (wire >= wire_count_ ||
                source_cost(static_cast<PortId>(port), wire) != cost) {
                throw DataError("lookahead reachable-wire list is invalid");
            }
        }
        if (begin == end) {
            plane_state_[port] = kPlaneUnavailable;
        }
    }
}

void MapLookahead::build_irregular_first_hops(
    const Architecture& architecture) {
    const auto nets = architecture.nets();
    const std::size_t words = (instance_count_ + 63U) / 64U;
    const std::size_t cells =
        static_cast<std::size_t>(Architecture::kGridWidth) *
        Architecture::kGridHeight;
    arrival_words_ = (cells + 63U) / 64U;
    // 每条线在全部实例上的不规则位列，以及按落点坐标的到达规则位列。
    std::vector<std::uint64_t> columns(wire_count_ * words, 0);
    std::vector<std::uint64_t> arrivals(wire_count_ * arrival_words_, 0);
    for (std::size_t inst = 0; inst < instance_count_; ++inst) {
        const int x = architecture.x_of(static_cast<InstId>(inst));
        const int y = architecture.y_of(static_cast<InstId>(inst));
        for (std::size_t wire = 0; wire < wire_count_; ++wire) {
            GraphEdge net;
            const bool resolved = architecture.resolved_net(
                {static_cast<InstId>(inst), nets[wire].from}, net);
            const bool nominal =
                resolved &&
                architecture.x_of(net.to.inst) == x + wire_dx_[wire] &&
                architecture.y_of(net.to.inst) == y + wire_dy_[wire];
            if (!nominal) {
                columns[wire * words + (inst >> 6U)] |= std::uint64_t{1}
                                                        << (inst & 63U);
            }
            if (resolved && !nominal) {
                shifted_arrivals_.push_back(
                    (std::uint64_t{net.to.inst} << 32U) |
                    (std::uint64_t{wire} << 16U) | inst);
            }
            if (!nominal) {
                continue;
            }
            const auto landing_x =
                static_cast<std::uint16_t>(x + wire_dx_[wire]);
            const auto landing_y =
                static_cast<std::uint16_t>(y + wire_dy_[wire]);
            if (net.delay ==
                architecture.line_delay_unchecked(static_cast<std::uint16_t>(x),
                                                  static_cast<std::uint16_t>(y),
                                                  landing_x, landing_y)) {
                const std::size_t cell = static_cast<std::size_t>(landing_y) *
                                             Architecture::kGridWidth +
                                         landing_x;
                arrivals[wire * arrival_words_ + cell / 64U] |= std::uint64_t{1}
                                                                << (cell % 64U);
            }
        }
    }
    std::sort(shifted_arrivals_.begin(), shifted_arrivals_.end());
    // 还有别的 Net（被 Block 改变落点）落在同一格时取最小值，逐行处理。
    for (const std::uint64_t entry : shifted_arrivals_) {
        const auto landing = static_cast<InstId>(entry >> 32U);
        const std::size_t wire = (entry >> 16U) & 0xFFFFU;
        const std::size_t cell =
            static_cast<std::size_t>(architecture.y_of(landing)) *
                Architecture::kGridWidth +
            architecture.x_of(landing);
        arrivals[wire * arrival_words_ + cell / 64U] &=
            ~(std::uint64_t{1} << (cell % 64U));
    }
    {
        std::vector<std::size_t> representatives;
        arrival_targets_.assign(port_count_, ArrivalTarget{});
        std::vector<std::uint16_t> wire_group(wire_count_);
        for (std::size_t wire = 0; wire < wire_count_; ++wire) {
            const auto column = arrivals.begin() + static_cast<std::ptrdiff_t>(
                                                       wire * arrival_words_);
            std::size_t index = 0;
            while (index < representatives.size() &&
                   !std::equal(
                       column,
                       column + static_cast<std::ptrdiff_t>(arrival_words_),
                       arrivals.begin() +
                           static_cast<std::ptrdiff_t>(representatives[index] *
                                                       arrival_words_))) {
                ++index;
            }
            if (index == representatives.size()) {
                representatives.push_back(wire);
                arrival_regular_.insert(
                    arrival_regular_.end(), column,
                    column + static_cast<std::ptrdiff_t>(arrival_words_));
            }
            wire_group[wire] = static_cast<std::uint16_t>(index);
        }
        for (std::size_t port = 0; port < port_count_; ++port) {
            const std::uint16_t wire = arrival_wire_[port];
            if (wire != kNoForcedWire) {
                arrival_targets_[port] = {nets[wire].from, wire_dx_[wire],
                                          wire_dy_[wire], wire_group[wire]};
            }
        }
    }
    // 位列完全相同的线归为一组；组的代表是第一条出现的线。
    std::vector<std::size_t> representatives;
    std::vector<std::uint8_t> group(wire_count_);
    for (std::size_t wire = 0; wire < wire_count_; ++wire) {
        const auto column =
            columns.begin() + static_cast<std::ptrdiff_t>(wire * words);
        std::size_t index = 0;
        while (index < representatives.size() &&
               !std::equal(
                   column, column + static_cast<std::ptrdiff_t>(words),
                   columns.begin() + static_cast<std::ptrdiff_t>(
                                         representatives[index] * words))) {
            ++index;
        }
        if (index == representatives.size()) {
            representatives.push_back(wire);
        }
        group[wire] = static_cast<std::uint8_t>(std::min<std::size_t>(
            index, std::numeric_limits<std::uint8_t>::max()));
    }
    const auto cell_of = [&architecture](std::size_t inst) {
        const auto id = static_cast<InstId>(inst);
        return static_cast<std::size_t>(architecture.y_of(id)) *
                   Architecture::kGridWidth +
               architecture.x_of(id);
    };
    const auto irregular = [&](std::size_t wire, std::size_t inst) {
        return ((columns[wire * words + (inst >> 6U)] >> (inst & 63U)) & 1U) !=
               0U;
    };
    irregular_grouped_ = representatives.size() <= 32U;
    if (irregular_grouped_) {
        irregular_group_ = std::move(group);
        irregular_mask_.assign(cells, 0U);
        irregular_words_ = (cells + 63U) / 64U;
        irregular_cells_.assign(representatives.size() * irregular_words_, 0U);
        for (std::size_t index = 0; index < representatives.size(); ++index) {
            for (std::size_t inst = 0; inst < instance_count_; ++inst) {
                if (irregular(representatives[index], inst)) {
                    const std::size_t cell = cell_of(inst);
                    irregular_mask_[cell] |= std::uint32_t{1} << index;
                    irregular_cells_[index * irregular_words_ + cell / 64U] |=
                        std::uint64_t{1} << (cell % 64U);
                }
            }
        }
        return;
    }
    irregular_bits_.assign((cells * wire_count_ + 63U) / 64U, 0U);
    for (std::size_t wire = 0; wire < wire_count_; ++wire) {
        for (std::size_t inst = 0; inst < instance_count_; ++inst) {
            if (irregular(wire, inst)) {
                const std::size_t bit = cell_of(inst) * wire_count_ + wire;
                irregular_bits_[bit >> 6U] |= std::uint64_t{1} << (bit & 63U);
            }
        }
    }
}

TotalDelay MapLookahead::arrival_estimate(const Architecture& architecture,
                                          Node from, Node to) const {
    const std::uint16_t wire = arrival_wire_[to.port];
    const PortId driver = architecture.nets()[wire].from;
    TotalDelay best = TiTables::kUnreachable;
    const auto relax = [&](InstId inst) {
        GraphEdge net;
        if (architecture.resolved_net({inst, driver}, net) && net.to == to) {
            // 没有剖面模型时，到起点的估计不可用就跳过这个起点。
            const TotalDelay head =
                profile_ ? estimate_delay(architecture, from, {inst, driver})
                         : reduced_estimate(architecture, from, {inst, driver});
            if (head != TiTables::kUnreachable) {
                best =
                    std::min(best, head + static_cast<TotalDelay>(net.delay));
            }
        }
    };
    const int x = static_cast<int>(architecture.x_of(to.inst)) - wire_dx_[wire];
    const int y = static_cast<int>(architecture.y_of(to.inst)) - wire_dy_[wire];
    if (x >= 0 && x < Architecture::kGridWidth && y >= 0 &&
        y < Architecture::kGridHeight) {
        const InstId inst = architecture.instance_at(
            static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(y));
        if (inst != kInvalidInstId) {
            relax(inst);
        }
    }
    const std::uint64_t key =
        (std::uint64_t{to.inst} << 32U) | (std::uint64_t{wire} << 16U);
    for (auto entry = std::lower_bound(shifted_arrivals_.begin(),
                                       shifted_arrivals_.end(), key);
         entry != shifted_arrivals_.end() && (*entry >> 16U) == (key >> 16U);
         ++entry) {
        relax(static_cast<InstId>(*entry & 0xFFFFU));
    }
    return best;
}

TotalDelay MapLookahead::reduced_estimate(const Architecture& architecture,
                                          Node from, Node to) const {
    if (from == to) {
        return 0U;
    }
    if (from.inst == to.inst) {
        const std::uint16_t local = local_cost(from.port, to.port);
        if (local != kMissingLookahead) {
            return local;
        }
    }
    const auto direct = [&](Node source_node) {
        if (ti_tables_ == nullptr) {
            return TiTables::kUnreachable;
        }
        const std::uint16_t source = ti_tables_->from_index(source_node.port);
        const std::uint16_t target = ti_tables_->to_index(to.port);
        return source == TiTables::kNoIndex || target == TiTables::kNoIndex
                   ? TiTables::kUnreachable
                   : ti_estimate(architecture, source_node, to, source, target);
    };
    const TotalDelay delay = direct(from);
    if (delay != TiTables::kUnreachable) {
        return delay;
    }
    // From 的每条 Arc 出边（同一实例内）之后从 Arc 终点查 TI 表：最短路
    // 必经其中一条，这是精确归约（只用于少见行）。
    TotalDelay best = TiTables::kUnreachable;
    for (const ArcEdge& arc : architecture.outgoing_arcs(from.port)) {
        const Node next{from.inst, arc.to};
        const TotalDelay rest = next == to ? 0U : direct(next);
        if (rest != TiTables::kUnreachable) {
            best = std::min(best, static_cast<TotalDelay>(arc.delay) + rest);
        }
    }
    return best;
}

TotalDelay MapLookahead::fallback_estimate(const Architecture& architecture,
                                           Node from, Node to) const {
    const TotalDelay delay = reduced_estimate(architecture, from, to);
    if (delay != TiTables::kUnreachable) {
        return delay;
    }
    // 不可达的端口对（不会出现在精确最短路数据里）：单调 Line。
    return architecture.line_delay_unchecked(
        architecture.x_of(from.inst), architecture.y_of(from.inst),
        architecture.x_of(to.inst), architecture.y_of(to.inst));
}

TotalDelay MapLookahead::estimate_row(const Architecture& architecture,
                                      const RequestEndpoints& request) const {
    return estimate_delay(
        architecture,
        {architecture.instance_at(request.from_x, request.from_y),
         request.from_port},
        {architecture.instance_at(request.to_x, request.to_y),
         request.to_port});
}

RequestBucketMap MapLookahead::request_buckets() const {
    RequestBucketMap map;
    map.to_covered.assign(port_count_, 0U);
    if (ti_tables_ == nullptr) {
        map.fallback = 0;
        map.from_bucket.assign(port_count_, 0U);
        return map;
    }
    const TiTables& tables = *ti_tables_;
    map.fallback = static_cast<std::uint16_t>(tables.source_count());
    map.arrival_offset = static_cast<std::uint16_t>(map.fallback + 1U);
    map.from_bucket.resize(port_count_);
    map.to_arrival.assign(port_count_, 0U);
    for (std::size_t port = 0; port < port_count_; ++port) {
        const std::uint16_t source =
            tables.from_index(static_cast<PortId>(port));
        map.from_bucket[port] =
            source == TiTables::kNoIndex ? map.fallback : source;
        map.to_covered[port] =
            tables.to_index(static_cast<PortId>(port)) != TiTables::kNoIndex
                ? 1U
                : 0U;
        // 到达端口：estimate_delay 在直接查表失败后走 arrival_estimate，
        // 驱动端 Z_w 是 TI To 端口时它的名义分支可以批处理。
        map.to_arrival[port] =
            map.to_covered[port] == 0U &&
                    arrival_wire_[port] != kNoForcedWire &&
                    tables.to_index(arrival_targets_[port].driver) !=
                        TiTables::kNoIndex
                ? 1U
                : 0U;
    }
    return map;
}

void MapLookahead::estimate_batch(const Architecture& architecture,
                                  std::span<const RequestEndpoints> requests,
                                  std::span<TotalDelay> delays,
                                  EstimateScratch& scratch) const {
    const std::size_t count = requests.size();
    if (delays.size() < count) {
        throw std::logic_error("estimate_batch: output span is too small");
    }
    if (ti_tables_ == nullptr) {
        estimate_bucket(architecture, 0, requests, delays.data(), scratch);
        return;
    }

    // 按 From 端口计数排序（稳定）；非 TI 端口对放最后一个桶。结果按桶序
    // 写入 results，最后按输入顺序从各桶的游标依次取回（桶内保持输入
    // 顺序），省掉乱序写回。
    const RequestBucketMap map = request_buckets();
    const std::size_t buckets = map.bucket_count();
    scratch.counts.assign(buckets + 1U, 0U);
    scratch.keys.resize(count);
    scratch.sorted.resize(count);
    scratch.results.resize(count);
    for (std::size_t index = 0; index < count; ++index) {
        const RequestEndpoints& request = requests[index];
        const std::uint16_t key =
            map.bucket(request.from_port, request.to_port);
        scratch.keys[index] = key;
        ++scratch.counts[std::size_t{key} + 1U];
    }
    for (std::size_t bucket = 1; bucket <= buckets; ++bucket) {
        scratch.counts[bucket] += scratch.counts[bucket - 1U];
    }
    scratch.cursors.assign(scratch.counts.begin(), scratch.counts.end() - 1);
    for (std::size_t index = 0; index < count; ++index) {
        scratch.sorted[scratch.cursors[scratch.keys[index]]++] =
            requests[index];
    }
    for (std::size_t bucket = 0; bucket < buckets; ++bucket) {
        const std::size_t first = scratch.counts[bucket];
        estimate_bucket(
            architecture, bucket,
            std::span<const RequestEndpoints>(scratch.sorted)
                .subspan(first, scratch.counts[bucket + 1U] - first),
            scratch.results.data() + first, scratch);
    }
    scratch.cursors.assign(scratch.counts.begin(), scratch.counts.end() - 1);
    gather_results(std::span<const std::uint16_t>(scratch.keys).first(count),
                   scratch.cursors.data(), scratch.results.data(),
                   delays.data());
}

void MapLookahead::estimate_buckets(const Architecture& architecture,
                                    std::span<const RequestBucket> buckets,
                                    std::span<const std::uint16_t> keys,
                                    std::span<TotalDelay> delays,
                                    EstimateScratch& scratch) const {
    const std::size_t count = keys.size();
    std::size_t total = 0;
    for (const RequestBucket& bucket : buckets) {
        total += bucket.size;
    }
    if (delays.size() < count || total != count ||
        buckets.size() != request_buckets_count()) {
        throw std::logic_error("estimate_buckets: buckets do not match");
    }
    if (ti_tables_ == nullptr) {
        // 只有一个桶，按输入顺序。
        estimate_bucket(architecture, 0, buckets[0].rows(), delays.data(),
                        scratch);
        return;
    }
    scratch.counts.assign(buckets.size() + 1U, 0U);
    for (std::size_t bucket = 0; bucket < buckets.size(); ++bucket) {
        scratch.counts[bucket + 1U] =
            scratch.counts[bucket] + buckets[bucket].size;
    }
    scratch.results.resize(count);
    for (std::size_t bucket = 0; bucket < buckets.size(); ++bucket) {
        estimate_bucket(architecture, bucket, buckets[bucket].rows(),
                        scratch.results.data() + scratch.counts[bucket],
                        scratch);
    }
    scratch.cursors.assign(scratch.counts.begin(), scratch.counts.end() - 1);
    gather_results(keys.first(count), scratch.cursors.data(),
                   scratch.results.data(), delays.data());
}

void MapLookahead::estimate_bucket(const Architecture& architecture,
                                   std::size_t bucket,
                                   std::span<const RequestEndpoints> rows,
                                   TotalDelay* results,
                                   EstimateScratch& scratch) const {
    const std::size_t count = rows.size();
    if (count == 0U) {
        return;
    }
    const auto from_node = [&architecture](const RequestEndpoints& request) {
        return Node{architecture.instance_at(request.from_x, request.from_y),
                    request.from_port};
    };
    const auto to_node = [&architecture](const RequestEndpoints& request) {
        return Node{architecture.instance_at(request.to_x, request.to_y),
                    request.to_port};
    };
    if (ti_tables_ == nullptr) {
        constexpr std::size_t kAhead = 8;
        for (std::size_t index = 0; index < count; ++index) {
            if (index + kAhead < count) {
                const RequestEndpoints& ahead = rows[index + kAhead];
                prefetch(architecture, from_node(ahead), to_node(ahead));
            }
            results[index] = estimate_delay(
                architecture, from_node(rows[index]), to_node(rows[index]));
        }
        return;
    }
    const TiTables& tables = *ti_tables_;
    // 桶号：[0, sources) 普通桶，sources 回退桶，其后是同样排列的到达子桶。
    const std::size_t sources = tables.source_count();
    const bool arrival = bucket > sources;
    const std::size_t source = arrival ? bucket - sources - 1U : bucket;
    if (source >= sources) {
        // 回退桶（非 TI 端口对），以及没有表的 From 的到达子桶：逐行估计。
        for (std::size_t index = 0; index < count; ++index) {
            results[index] = estimate_delay(
                architecture, from_node(rows[index]), to_node(rows[index]));
        }
        return;
    }

    const bool rotated = tables.prober(source).rotated();
#if defined(VTR_EXACT_TI_AVX2)
    if (avx2_) {
        estimate_ti_rows_avx2(architecture, source, rotated, arrival, rows,
                              results, scratch);
        return;
    }
#endif
    estimate_ti_rows_sse2(architecture, source, rotated, arrival, rows, results,
                          scratch);
}

// TI 快路径的同一段循环编译两次：SSE2 内核，以及 target("avx2") 区段内的
// AVX2 内核（区段内只定义这一个函数，其余代码不受影响）。
#define VTR_EXACT_TI_ROWS estimate_ti_rows_sse2
#define VTR_EXACT_TI_PROBE_COST TiTables::probe_cost
#include "ti_batch_rows.inc"
#undef VTR_EXACT_TI_ROWS
#undef VTR_EXACT_TI_PROBE_COST

#if defined(VTR_EXACT_TI_AVX2)
#pragma GCC push_options
#pragma GCC target("avx2")
#define VTR_EXACT_TI_ROWS estimate_ti_rows_avx2
#define VTR_EXACT_TI_PROBE_COST ti_probe_cost_avx2
#include "ti_batch_rows.inc"
#undef VTR_EXACT_TI_ROWS
#undef VTR_EXACT_TI_PROBE_COST
#pragma GCC pop_options
#endif

const std::uint16_t* MapLookahead::decode_wire_map() const {
    const std::size_t count = wire_count_ * map_plane_;
    wire_map_storage_ = ImageBuffer(count * sizeof(std::uint16_t));
    auto* const decoded =
        reinterpret_cast<std::uint16_t*>(wire_map_storage_.bytes().data());
    std::copy(encoded_wire_map_, encoded_wire_map_ + count, decoded);
    const std::size_t rows = map_plane_ / map_width_;
    for (std::size_t wire = 0; wire < wire_count_; ++wire) {
        decode_plane_rows({decoded + wire * map_plane_, map_plane_}, map_width_,
                          rows, static_cast<std::size_t>(-dy_min_),
                          kPlaneRowLag);
    }
    wire_map_ = decoded;
    return wire_map_;
}

const std::uint16_t* MapLookahead::build_source_plane(PortId port) const {
    const std::uint16_t* const wire_map = decoded_wire_map();
    if (plane_arena_ == nullptr) {
        // 只预留虚拟空间；实际只提交被请求端口的平面页。
        plane_storage_ =
            ImageBuffer(port_count_ * map_plane_ * sizeof(std::uint16_t));
        plane_arena_ =
            reinterpret_cast<std::uint16_t*>(plane_storage_.bytes().data());
    }
    std::uint16_t* const plane =
        plane_arena_ + static_cast<std::size_t>(port) * map_plane_;
    const std::uint32_t begin = reachable_offsets_[port];
    const std::uint32_t end = reachable_offsets_[port + 1U];
    // 逐 wire 做饱和加法再取 min：缺失值 0xFFFF 加上非负代价仍饱和为
    // 0xFFFF，不会压低结果；内层循环是连续数组，可被编译器向量化。
    std::fill(plane, plane + map_plane_, kMissingLookahead);
    for (std::uint32_t index = begin; index < end; ++index) {
        const std::uint16_t* const body =
            wire_map +
            static_cast<std::size_t>(reachable_entries_[index * 2U]) *
                map_plane_;
        const std::uint32_t cost = reachable_entries_[index * 2U + 1U];
        for (std::size_t coordinate = 0; coordinate < map_plane_;
             ++coordinate) {
            const std::uint32_t sum = body[coordinate] + cost;
            const auto clipped = static_cast<std::uint16_t>(
                sum < kMissingLookahead ? sum : kMissingLookahead);
            plane[coordinate] = std::min(plane[coordinate], clipped);
        }
    }
    // 结果为 0xFFFF 时区分“全部缺失”与“有效和溢出”；后者退回逐线循环。
    for (std::size_t coordinate = 0; coordinate < map_plane_; ++coordinate) {
        if (plane[coordinate] != kMissingLookahead) {
            continue;
        }
        for (std::uint32_t index = begin; index < end; ++index) {
            if (wire_map[static_cast<std::size_t>(
                             reachable_entries_[index * 2U]) *
                             map_plane_ +
                         coordinate] != kMissingLookahead) {
                plane_state_[port] = kPlaneUnavailable;
                return nullptr;
            }
        }
    }
    plane_state_[port] = kPlaneReady;
    return plane;
}

}  // namespace vtr_exact
