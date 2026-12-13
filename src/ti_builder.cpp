#include "vtr_exact/ti_builder.hpp"

// TI 表生成。每个 From 端口：
//   1. 虚拟网格上（线型 w，位移 D）状态的 Dial Dijkstra：dist[w][D] 为到达
//      线 w 末端（I_w）的精确代价。线间转移代价取同一 SRB 内的 Arc 闭包，
//      Net 本身没有固有延时（Gap Line / Block 在运行期另算）。
//   2. 分组平面 P[g][D] = min_{w∈g} dist[w][D]，交错成 [D][g] 后行差分。
//   3. 近场逐线保存 dist[w][D]；远场对每条线按单元取 dist[w][D] - P[g(w)][D]
//      的加权中位数（权重 = 均匀实例对的位移频数 / 近似真值，与官方相对
//      误差评分一致）。与 To 端口无关：到达代价在运行期按端口查。
//   4. 公开答案之外的同类端口（extra，TiExtraMode）：混合端口建自己的平面
//      与近场，远场偏移在同类端口的偏移表 × 8 种 lane 轮换中挑选（先按
//      逐线相对误差粗筛，再按 TI 部分得分，To 端口按公开答案频率加权，近似
//      用自己的平面）；有公开双胞胎的端口建完整的表；别名端口只挑选借用
//      的表与轮换。
//   5. A/B 双胞胎（同类、只经自身 Net 离开、Net 位移与到达 lane 相同）的
//      平面与偏移存成对另一方的残差（公开的一方为基表）。

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "vtr_exact/calibration.hpp"
#include "vtr_exact/lookahead_builder.hpp"
#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/ti_format.hpp"

namespace vtr_exact {
namespace {

constexpr std::uint16_t kInf = kTiMissing;
constexpr std::size_t kOffsetBins = 256;  // 远场偏移按 uint8 保存
constexpr std::uint32_t kFarSentinel =
    std::numeric_limits<std::uint32_t>::max();
// 单元内没有可达位移时的偏移：最大值，查询时这条线几乎不会胜出。
constexpr std::uint8_t kNoOffset = 255;
// 权重分母中 Gap Line 的近似：每列约 8 ps。
constexpr float kLinePerColumn = 8.0F;

void store_u16(std::uint8_t* output, std::uint16_t value) noexcept {
    output[0] = static_cast<std::uint8_t>(value & 0xFFU);
    output[1] = static_cast<std::uint8_t>(value >> 8U);
}

// 到达端口名形如 IDE[3]：方括号内是 lane 号。无法解析时按线下标分组，
// 分组只影响精度，不影响正确性（偏移按同一分组拟合）。
[[nodiscard]] std::uint16_t lane_group(const std::string& name,
                                       std::size_t wire) {
    const std::size_t open = name.find('[');
    const std::size_t close =
        open == std::string::npos ? open : name.find(']', open);
    if (close != std::string::npos && close > open + 1U) {
        std::size_t lane = 0;
        bool digits = true;
        for (std::size_t index = open + 1U; index < close; ++index) {
            const char letter = name[index];
            if (letter < '0' || letter > '9') {
                digits = false;
                break;
            }
            lane = lane * 10U + static_cast<std::size_t>(letter - '0');
        }
        if (digits) {
            return static_cast<std::uint16_t>(lane % kTiGroupCount);
        }
    }
    return static_cast<std::uint16_t>(wire % kTiGroupCount);
}

struct Transition {
    std::uint16_t wire{};
    std::uint16_t cost{};
};

// 所有端口共享的只读数据。
struct Context {
    explicit Context(const Architecture& source) : architecture(source) {}

    const Architecture& architecture;
    std::vector<int> wire_at;  // [slot] -> 线，空槽为 -1
    std::size_t ports{};
    std::size_t wires{};
    std::vector<std::uint16_t> local;  // [from * ports + to]
    std::vector<std::int16_t> wire_dx;
    std::vector<std::int16_t> wire_dy;
    std::vector<std::uint16_t> wire_group;
    std::vector<std::uint16_t> wire_slot;
    std::vector<std::uint32_t> successor_offsets;  // CSR：线 w 到达后可转入的线
    std::vector<Transition> successors;
    std::vector<std::uint16_t> arrivals;  // [port][slot]
    std::vector<std::uint16_t> distance_bin;
    TiMetadata metadata;
    TiLayout layout;
    std::size_t width{};
    std::size_t height{};
    std::size_t plane{};
    int center_x{};
    int center_y{};
    std::uint32_t ring{};  // Dial 桶数（2 的幂，大于任一转移代价）
    std::vector<float> base_weight;  // [D] 均匀实例对的位移频数
    std::vector<float> line_bias;    // [D] 权重分母中的 Line 近似
    // 远场位移按单元分组（单元内按位移递增）：拟合时逐单元收集，直方图
    // 只占一个 L1 大小的数组。
    std::vector<std::uint32_t> far_order;
    std::vector<std::uint32_t> far_start;  // [cell]，长度 cell_count + 1
};

class WireSearch {
public:
    explicit WireSearch(const Context& context)
        : context_(context),
          distance_(context.wires * context.plane, kInf),
          buckets_(context.ring) {}

    void run(PortId source) {
        std::fill(distance_.begin(), distance_.end(), kInf);
        const auto nets = context_.architecture.nets();
        for (std::size_t wire = 0; wire < context_.wires; ++wire) {
            const std::uint16_t cost =
                context_
                    .local[static_cast<std::size_t>(source) * context_.ports +
                           nets[wire].from];
            if (cost != kInf) {
                push(wire, context_.center_x + context_.wire_dx[wire],
                     context_.center_y + context_.wire_dy[wire], cost);
            }
        }
        const std::uint32_t mask = context_.ring - 1U;
        for (std::uint32_t current = 0; pending_ != 0; ++current) {
            std::vector<std::uint32_t>& bucket = buckets_[current & mask];
            while (!bucket.empty()) {
                const std::uint32_t state = bucket.back();
                bucket.pop_back();
                --pending_;
                if (distance_[state] != current) {
                    continue;
                }
                const std::size_t wire = state / context_.plane;
                const std::size_t position = state % context_.plane;
                const int x = static_cast<int>(position % context_.width);
                const int y = static_cast<int>(position / context_.width);
                for (std::uint32_t index = context_.successor_offsets[wire];
                     index < context_.successor_offsets[wire + 1U]; ++index) {
                    const Transition& next = context_.successors[index];
                    push(next.wire, x + context_.wire_dx[next.wire],
                         y + context_.wire_dy[next.wire], current + next.cost);
                }
            }
        }
    }

    [[nodiscard]] const std::uint16_t* plane(std::size_t wire) const noexcept {
        return distance_.data() + wire * context_.plane;
    }

private:
    void push(std::size_t wire, int x, int y, std::uint32_t cost) {
        if (x < 0 || y < 0 || static_cast<std::size_t>(x) >= context_.width ||
            static_cast<std::size_t>(y) >= context_.height || cost >= kInf) {
            return;
        }
        const std::size_t state = wire * context_.plane +
                                  static_cast<std::size_t>(y) * context_.width +
                                  static_cast<std::size_t>(x);
        if (cost < distance_[state]) {
            distance_[state] = static_cast<std::uint16_t>(cost);
            buckets_[cost & (context_.ring - 1U)].push_back(
                static_cast<std::uint32_t>(state));
            ++pending_;
        }
    }

    const Context& context_;
    std::vector<std::uint16_t> distance_;  // [wire][D]
    std::vector<std::vector<std::uint32_t>> buckets_;
    std::size_t pending_{};
};

// counts：平面表、偏移表与 From 端口（source）的个数。
struct TableCounts {
    std::size_t planes{};
    std::size_t offsets{};
    std::size_t sources{};
};

[[nodiscard]] Context make_context(const Architecture& architecture,
                                   const TableCounts& counts,
                                   const TiCellOptions& cells) {
    Context context(architecture);
    context.ports = architecture.port_count();
    context.wires = architecture.net_count();
    const auto nets = architecture.nets();
    if (context.wires == 0 || counts.planes == 0 || counts.offsets == 0 ||
        counts.sources == 0 || counts.planes >= kTiNoBase ||
        counts.offsets >= kTiNoBase || context.ports >= kTiMissing) {
        throw DataError("TI tables need Net wires and From ports");
    }
    if (cells.exact_x > Architecture::kGridWidth ||
        cells.exact_y > Architecture::kGridHeight ||
        cells.distance_limits.size() + 1U > 64U ||
        !std::is_sorted(cells.distance_limits.begin(),
                        cells.distance_limits.end()) ||
        cells.x_bands.size() > kTiMaxBands ||
        cells.y_bands.size() > kTiMaxBands) {
        throw DataError("TI cell options are invalid");
    }
    context.local = local_arc_distances(architecture);

    std::uint32_t modulo_x = 1;
    std::uint32_t modulo_y = 1;
    context.wire_dx.resize(context.wires);
    context.wire_dy.resize(context.wires);
    context.wire_group.resize(context.wires);
    context.wire_slot.resize(context.wires);
    std::array<std::uint16_t, kTiGroupCount> filled{};
    for (std::size_t wire = 0; wire < context.wires; ++wire) {
        context.wire_dx[wire] = nets[wire].delta_x;
        context.wire_dy[wire] = nets[wire].delta_y;
        modulo_x = std::max<std::uint32_t>(
            modulo_x, static_cast<std::uint32_t>(std::abs(nets[wire].delta_x)));
        modulo_y = std::max<std::uint32_t>(
            modulo_y, static_cast<std::uint32_t>(std::abs(nets[wire].delta_y)));
        const std::uint16_t group =
            lane_group(architecture.port(nets[wire].to).name, wire);
        if (filled[group] >= kTiLaneSlots) {
            throw DataError("too many wires in one TI lane group");
        }
        context.wire_group[wire] = group;
        context.wire_slot[wire] =
            static_cast<std::uint16_t>(group * kTiLaneSlots + filled[group]++);
    }
    context.wire_at.assign(kTiSlots, -1);
    for (std::size_t wire = 0; wire < context.wires; ++wire) {
        context.wire_at[context.wire_slot[wire]] = static_cast<int>(wire);
    }

    // 线 w 到达 I_w 后，经同一 SRB 的 Arc 闭包转入线 w' 的驱动端 Z_w'。
    std::uint32_t maximum_cost = 1;
    context.successor_offsets.assign(context.wires + 1U, 0);
    for (std::size_t wire = 0; wire < context.wires; ++wire) {
        context.successor_offsets[wire] =
            static_cast<std::uint32_t>(context.successors.size());
        for (std::size_t next = 0; next < context.wires; ++next) {
            const std::uint16_t cost =
                context.local[static_cast<std::size_t>(nets[wire].to) *
                                  context.ports +
                              nets[next].from];
            if (cost != kInf) {
                context.successors.push_back(
                    {static_cast<std::uint16_t>(next), cost});
                maximum_cost = std::max<std::uint32_t>(maximum_cost, cost);
            }
        }
    }
    context.successor_offsets[context.wires] =
        static_cast<std::uint32_t>(context.successors.size());
    for (std::size_t port = 0; port < context.ports; ++port) {
        for (std::size_t wire = 0; wire < context.wires; ++wire) {
            const std::uint16_t cost =
                context.local[static_cast<std::size_t>(port) * context.ports +
                              nets[wire].from];
            if (cost != kInf) {
                maximum_cost = std::max<std::uint32_t>(maximum_cost, cost);
            }
        }
    }
    context.ring = std::bit_ceil(maximum_cost + 1U);

    // 每个端口经各条线到达的代价（线末端 I_w 经 Arc 到端口）。
    context.arrivals.assign(context.ports * kTiSlots, kInf);
    for (std::size_t port = 0; port < context.ports; ++port) {
        for (std::size_t wire = 0; wire < context.wires; ++wire) {
            context.arrivals[port * kTiSlots + context.wire_slot[wire]] =
                context.local[static_cast<std::size_t>(nets[wire].to) *
                                  context.ports +
                              port];
        }
    }

    TiMetadata& metadata = context.metadata;
    metadata.grid_width = Architecture::kGridWidth;
    metadata.grid_height = Architecture::kGridHeight;
    metadata.port_count = static_cast<std::uint32_t>(context.ports);
    metadata.wire_count = static_cast<std::uint32_t>(context.wires);
    metadata.plane_count = static_cast<std::uint32_t>(counts.planes);
    metadata.offset_count = static_cast<std::uint32_t>(counts.offsets);
    metadata.source_count = static_cast<std::uint32_t>(counts.sources);
    metadata.group_count = static_cast<std::uint32_t>(kTiGroupCount);
    metadata.lane_slots = static_cast<std::uint32_t>(kTiLaneSlots);
    metadata.near_radius = static_cast<std::uint32_t>(kTiNearRadius);
    metadata.exact_x = cells.exact_x;
    metadata.modulo_x = modulo_x;
    metadata.exact_y = cells.exact_y;
    metadata.modulo_y = modulo_y;
    metadata.x_band_count = static_cast<std::uint32_t>(cells.x_bands.size());
    metadata.y_band_count = static_cast<std::uint32_t>(cells.y_bands.size());
    for (std::size_t band = 0; band < cells.x_bands.size(); ++band) {
        metadata.x_bands[band] = static_cast<std::uint16_t>(
            std::min<std::uint32_t>(cells.x_bands[band], 0xFFFFU));
    }
    for (std::size_t band = 0; band < cells.y_bands.size(); ++band) {
        metadata.y_bands[band] = static_cast<std::uint16_t>(
            std::min<std::uint32_t>(cells.y_bands[band], 0xFFFFU));
    }
    if (!ti_axes_valid(metadata)) {
        throw DataError("TI cell bands are invalid");
    }
    metadata.distance_bins =
        static_cast<std::uint32_t>(cells.distance_limits.size() + 1U);
    metadata.block_count =
        static_cast<std::uint32_t>(architecture.gap_blocks().size());
    metadata.architecture_fingerprint = architecture.fingerprint();

    context.distance_bin.resize(ti_distance_span(metadata));
    for (std::size_t distance = 0; distance < context.distance_bin.size();
         ++distance) {
        std::size_t bin = 0;
        while (bin < cells.distance_limits.size() &&
               distance >= cells.distance_limits[bin]) {
            ++bin;
        }
        context.distance_bin[distance] = static_cast<std::uint16_t>(bin);
    }
    const std::vector<std::uint16_t> cell_map =
        ti_cell_map(metadata, context.distance_bin);
    const auto cell_count = static_cast<std::size_t>(
        std::count_if(cell_map.begin(), cell_map.end(),
                      [](std::uint16_t cell) { return cell != kTiNoCell; }));
    if (cell_count >= kTiNoCell) {
        throw DataError("too many TI far-field cells");
    }
    metadata.cell_count = static_cast<std::uint32_t>(cell_count);
    context.layout = ti_layout(metadata);

    context.width = context.layout.plane_width;
    context.height = context.layout.plane_height;
    context.plane = context.width * context.height;
    context.center_x = static_cast<int>(metadata.grid_width) - 1;
    context.center_y = static_cast<int>(metadata.grid_height) - 1;
    if (context.wires * context.plane >=
        std::numeric_limits<std::uint32_t>::max()) {
        throw DataError("TI search state count exceeds uint32");
    }
    std::vector<std::uint32_t> far_cell(context.plane, kFarSentinel);
    context.base_weight.resize(context.plane);
    context.line_bias.resize(context.plane);
    for (std::size_t position = 0; position < context.plane; ++position) {
        const int dx =
            static_cast<int>(position % context.width) - context.center_x;
        const int dy =
            static_cast<int>(position / context.width) - context.center_y;
        if (!ti_near(dx, dy)) {
            far_cell[position] =
                cell_map[ti_raw_cell(dx, dy, metadata, context.distance_bin)];
        }
        context.base_weight[position] =
            static_cast<float>(static_cast<int>(metadata.grid_width) -
                               std::abs(dx)) *
            static_cast<float>(static_cast<int>(metadata.grid_height) -
                               std::abs(dy));
        context.line_bias[position] =
            kLinePerColumn * static_cast<float>(std::abs(dx));
    }
    context.far_start.assign(cell_count + 1U, 0);
    for (const std::uint32_t cell : far_cell) {
        if (cell != kFarSentinel) {
            ++context.far_start[cell + 1U];
        }
    }
    for (std::size_t cell = 0; cell < cell_count; ++cell) {
        context.far_start[cell + 1U] += context.far_start[cell];
    }
    context.far_order.resize(context.far_start.back());
    std::vector<std::uint32_t> fill(context.far_start.begin(),
                                    context.far_start.end() - 1);
    for (std::size_t position = 0; position < context.plane; ++position) {
        const std::uint32_t cell = far_cell[position];
        if (cell != kFarSentinel) {
            context.far_order[fill[cell]++] =
                static_cast<std::uint32_t>(position);
        }
    }
    return context;
}

constexpr std::size_t kNoTable = std::numeric_limits<std::size_t>::max();

// 挑选借用来源的采样：远场位移的子网格（dy 每 4 行、dx 每 2 列）与参与
// 评分的 To 端口（公开答案中出现、到达线落在至多 2 个 lane 上）。
struct AliasSampling {
    struct Target {
        std::vector<std::pair<std::uint16_t, std::uint16_t>>
            arrivals;  // 槽位，代价
        double weight{};
    };
    std::vector<std::uint32_t> positions;
    std::vector<std::uint16_t> cells;  // [sample] 稠密远场单元
    std::vector<float> weights;    // [sample] 均匀实例对的位移频数
    std::vector<float> line_bias;  // [sample]
    std::vector<std::uint32_t> coarse;  // 粗筛用的样本下标
    std::vector<Target> targets;
};

[[nodiscard]] AliasSampling make_alias_sampling(
    const Context& context, std::span<const double> to_weight) {
    AliasSampling sampling;
    const TiMetadata& metadata = context.metadata;
    const std::vector<std::uint16_t> cell_map =
        ti_cell_map(metadata, context.distance_bin);
    for (int dy = -context.center_y; dy <= context.center_y; dy += 4) {
        for (int dx = -context.center_x; dx <= context.center_x; dx += 2) {
            if (ti_near(dx, dy)) {
                continue;
            }
            const std::size_t position =
                static_cast<std::size_t>(dy + context.center_y) *
                    context.width +
                static_cast<std::size_t>(dx + context.center_x);
            if (sampling.positions.size() % 8U == 0U) {
                sampling.coarse.push_back(
                    static_cast<std::uint32_t>(sampling.positions.size()));
            }
            sampling.positions.push_back(static_cast<std::uint32_t>(position));
            sampling.cells.push_back(
                cell_map[ti_raw_cell(dx, dy, metadata, context.distance_bin)]);
            sampling.weights.push_back(context.base_weight[position]);
            sampling.line_bias.push_back(context.line_bias[position]);
        }
    }
    for (std::size_t port = 0; port < context.ports && port < to_weight.size();
         ++port) {
        if (to_weight[port] <= 0.0) {
            continue;
        }
        AliasSampling::Target target;
        std::array<bool, kTiGroupCount> lanes{};
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            const std::uint16_t cost = context.arrivals[port * kTiSlots + slot];
            if (cost != kInf) {
                target.arrivals.emplace_back(static_cast<std::uint16_t>(slot),
                                             cost);
                lanes[slot / kTiLaneSlots] = true;
            }
        }
        if (target.arrivals.empty() ||
            std::count(lanes.begin(), lanes.end(), true) > 2) {
            continue;  // 运行期不是 TI To 端口
        }
        target.weight = to_weight[port];
        sampling.targets.push_back(std::move(target));
    }
    return sampling;
}

// 借用来源的候选：同类端口的平面表与偏移表序号（混合端口只用偏移表）。
struct Mate {
    std::uint16_t plane{};
    std::uint16_t offset{};
};

struct BorrowChoice {
    std::size_t mate{};  // mates 中的下标
    std::uint16_t rotation{};
    double score{};
};

// 一个端口的搜索与输出：平面、近场、远场偏移直接写入镜像；混合 / 别名
// 端口另在同类端口 × 8 种轮换中挑选借用的来源。
class PortWorker {
public:
    PortWorker(const Context& context, std::uint8_t* payload,
               const AliasSampling& sampling)
        : context_(context),
          payload_(payload),
          sampling_(sampling),
          search_(context),
          groups_(kTiGroupCount * context.plane),
          interleaved_(context.layout.plane_values),
          offset_(context.plane),
          weight_(context.plane),
          plane_(context.layout.plane_values),
          exact_(sampling.targets.size() * sampling.positions.size()) {}

    // 精确搜索后写平面表 plane（含近场）；offset 不为 kNoTable 时再拟合
    // 偏移表。
    void build(PortId port, std::size_t plane, std::size_t offset) {
        search_.run(port);
        build_planes(plane);
        write_near(plane);
        if (offset != kNoTable) {
            fit_all_offsets(offset_table(offset));
        }
    }

    // 混合端口（紧接 choose）：把自己的偏移拟合到 offsets（长度为一张偏移
    // 表），返回用它们时的 TI 部分得分（与 choose 的得分同一口径）。
    double own_offsets(std::vector<std::uint8_t>& offsets) {
        offsets.assign(context_.layout.offset_bytes, 0);
        fit_all_offsets(offsets.data());
        return target_score(offsets.data(), 0, true);
    }

    // own_plane 为真（混合端口，紧接同一端口的 build 调用）时近似用自己的
    // 平面加候选的偏移；否则（别名）先搜索，近似用候选的平面与偏移。
    BorrowChoice choose(PortId port, std::span<const Mate> mates,
                        bool own_plane) {
        if (!own_plane) {
            search_.run(port);
        }
        const std::size_t samples = sampling_.positions.size();
        for (std::size_t target = 0; target < sampling_.targets.size();
             ++target) {
            for (std::size_t sample = 0; sample < samples; ++sample) {
                std::uint32_t best = kInf;
                for (const auto& [slot, cost] :
                     sampling_.targets[target].arrivals) {
                    const std::uint16_t value =
                        search_.plane(static_cast<std::size_t>(
                            context_
                                .wire_at[slot]))[sampling_.positions[sample]];
                    if (value != kInf) {
                        best = std::min<std::uint32_t>(best, value + cost);
                    }
                }
                exact_[target * samples + sample] = static_cast<std::uint16_t>(
                    std::min<std::uint32_t>(best, kInf));
            }
        }
        // 粗筛：逐线相对误差（只看源端口能到达的线）。
        struct Candidate {
            double error{};
            std::size_t mate{};
            std::uint16_t rotation{};
        };
        std::vector<Candidate> candidates;
        for (std::size_t mate = 0; mate < mates.size(); ++mate) {
            if (!own_plane) {
                load_plane(mates[mate].plane);
            }
            for (unsigned rotation = 0; rotation < kTiGroupCount; ++rotation) {
                double error = 0.0;
                for (std::size_t wire = 0; wire < context_.wires; ++wire) {
                    const std::size_t slot = context_.wire_slot[wire];
                    const std::uint16_t* const distance = search_.plane(wire);
                    for (const std::uint32_t sample : sampling_.coarse) {
                        const std::uint32_t position =
                            sampling_.positions[sample];
                        const std::uint16_t exact = distance[position];
                        if (exact == kInf) {
                            continue;
                        }
                        const std::uint32_t approximate =
                            approximate_wire(offset_table(mates[mate].offset),
                                             slot, rotation, sample, own_plane);
                        const double relative =
                            approximate >= kInf
                                ? 1.0
                                : std::min(1.0,
                                           std::abs(static_cast<double>(
                                                        approximate) -
                                                    exact) /
                                               (exact +
                                                sampling_.line_bias[sample]));
                        error += sampling_.weights[sample] * relative;
                    }
                }
                candidates.push_back(
                    {error, mate, static_cast<std::uint16_t>(rotation)});
            }
        }
        std::stable_sort(candidates.begin(), candidates.end(),
                         [](const Candidate& left, const Candidate& right) {
                             return left.error < right.error;
                         });
        BorrowChoice best;
        best.score = -1.0;
        for (std::size_t index = 0;
             index < std::min<std::size_t>(candidates.size(), kFinalists);
             ++index) {
            const Candidate& candidate = candidates[index];
            if (!own_plane) {
                load_plane(mates[candidate.mate].plane);
            }
            const double score =
                target_score(offset_table(mates[candidate.mate].offset),
                             candidate.rotation, own_plane);
            if (score > best.score) {
                best = {candidate.mate, candidate.rotation, score};
            }
        }
        return best;
    }

private:
    static constexpr std::size_t kFinalists = 3;

    void build_planes(std::size_t table) {
        const std::size_t plane = context_.plane;
        std::fill(groups_.begin(), groups_.end(), kInf);
        for (std::size_t wire = 0; wire < context_.wires; ++wire) {
            const std::uint16_t* const distance = search_.plane(wire);
            std::uint16_t* const group =
                groups_.data() + context_.wire_group[wire] * plane;
            for (std::size_t position = 0; position < plane; ++position) {
                group[position] = std::min(group[position], distance[position]);
            }
        }
        for (std::size_t position = 0; position < plane; ++position) {
            for (std::size_t group = 0; group < kTiGroupCount; ++group) {
                interleaved_[position * kTiGroupCount + group] =
                    groups_[group * plane + position];
            }
        }
        encode_plane_rows(
            interleaved_, context_.width * kTiGroupCount, context_.height,
            static_cast<std::size_t>(context_.center_y), kPlaneRowLag);
        std::uint8_t* const output =
            payload_ + context_.layout.planes +
            table * context_.layout.plane_values * sizeof(std::uint16_t);
        for (std::size_t index = 0; index < interleaved_.size(); ++index) {
            store_u16(output + index * sizeof(std::uint16_t),
                      interleaved_[index]);
        }
    }

    // 近场：每条线的精确代价减去同一位移上它所在 lane 的平面值（缺失为
    // kInf），[slot][cell] 排列，低字节全部在前、高字节在后（格式见
    // ti_format.hpp）。
    void write_near(std::size_t table) {
        std::uint8_t* const near =
            payload_ + context_.layout.near +
            table * context_.layout.near_values * sizeof(std::uint16_t);
        const std::size_t values = context_.layout.near_values;
        std::fill(near, near + 2U * values, std::uint8_t{0xFF});
        for (int dy = -kTiNearRadius; dy <= kTiNearRadius; ++dy) {
            for (int dx = -kTiNearRadius; dx <= kTiNearRadius; ++dx) {
                const std::size_t position =
                    static_cast<std::size_t>(context_.center_y + dy) *
                        context_.width +
                    static_cast<std::size_t>(context_.center_x + dx);
                const std::size_t cell = ti_near_cell(dx, dy);
                for (std::size_t wire = 0; wire < context_.wires; ++wire) {
                    const std::uint16_t value = search_.plane(wire)[position];
                    const std::uint16_t base =
                        groups_[context_.wire_group[wire] * context_.plane +
                                position];
                    const std::uint16_t relative =
                        value == kInf
                            ? kInf
                            : static_cast<std::uint16_t>(value - base);
                    const std::size_t index =
                        std::size_t{context_.wire_slot[wire]} * kTiNearCells +
                        cell;
                    near[index] = static_cast<std::uint8_t>(relative & 0xFFU);
                    near[values + index] =
                        static_cast<std::uint8_t>(relative >> 8U);
                }
            }
        }
    }

    [[nodiscard]] std::uint8_t* offset_table(std::size_t table) const {
        return payload_ + context_.layout.offsets +
               table * context_.layout.offset_bytes;
    }

    void fit_all_offsets(std::uint8_t* table) {
        for (std::size_t wire = 0; wire < context_.wires; ++wire) {
            fit_offsets(table, wire);
        }
    }

    // 线 wire 的远场偏移写入偏移表 table（[slot][cell]）。
    void fit_offsets(std::uint8_t* table, std::size_t wire) {
        const std::size_t plane = context_.plane;
        const std::uint16_t* const distance = search_.plane(wire);
        const std::uint16_t* const group =
            groups_.data() + context_.wire_group[wire] * plane;
        // 偏移与权重按位移顺序算一遍，再逐单元收集到 L1 内的小直方图。
        for (std::size_t position = 0; position < plane; ++position) {
            const std::uint16_t value = distance[position];
            if (value == kInf) {
                weight_[position] = 0.0F;
                continue;
            }
            offset_[position] = static_cast<std::uint8_t>(std::min<std::size_t>(
                value - group[position], kOffsetBins - 1U));
            weight_[position] =
                context_.base_weight[position] /
                (static_cast<float>(value) + context_.line_bias[position]);
        }
        const std::size_t cells = context_.metadata.cell_count;
        std::uint8_t* const offsets = table + context_.wire_slot[wire] * cells;
        for (std::size_t cell = 0; cell < cells; ++cell) {
            std::array<float, kOffsetBins> counts{};
            double total = 0.0;
            for (std::uint32_t index = context_.far_start[cell];
                 index < context_.far_start[cell + 1U]; ++index) {
                const std::uint32_t position = context_.far_order[index];
                const float weight = weight_[position];
                if (weight > 0.0F) {
                    counts[offset_[position]] += weight;
                    total += weight;
                }
            }
            std::uint8_t median = kNoOffset;
            if (total > 0.0) {
                double cumulative = 0.0;
                for (std::size_t bin = 0; bin < kOffsetBins; ++bin) {
                    cumulative += counts[bin];
                    if (cumulative >= total / 2.0) {
                        median = static_cast<std::uint8_t>(bin);
                        break;
                    }
                }
            }
            offsets[cell] = median;
        }
    }

    void load_plane(std::uint16_t table) {
        if (table == loaded_) {
            return;
        }
        const std::uint8_t* const source = payload_ + context_.layout.planes +
                                           std::size_t{table} *
                                               context_.layout.plane_values *
                                               sizeof(std::uint16_t);
        std::memcpy(plane_.data(), source,
                    plane_.size() * sizeof(std::uint16_t));
        decode_plane_rows(
            plane_, context_.width * kTiGroupCount, context_.height,
            static_cast<std::size_t>(context_.center_y), kPlaneRowLag);
        loaded_ = table;
    }

    // 线槽位 slot 在第 sample 个样本上的 W 模型近似：偏移表 offsets 中
    // 轮换后的槽位；平面为自己的（own_plane，同一 lane）或已载入的候选
    // 平面（轮换后的 lane）。
    [[nodiscard]] std::uint32_t approximate_wire(const std::uint8_t* offsets,
                                                 std::size_t slot,
                                                 unsigned rotation,
                                                 std::size_t sample,
                                                 bool own_plane) const {
        const std::size_t borrowed = ti_rotated_slot(slot, rotation);
        if (context_.wire_at[borrowed] < 0) {
            return kInf;
        }
        const std::size_t position = sampling_.positions[sample];
        const std::uint16_t base =
            own_plane
                ? groups_[slot / kTiLaneSlots * context_.plane + position]
                : plane_[position * kTiGroupCount + borrowed / kTiLaneSlots];
        if (base == kInf) {
            return kInf;
        }
        const std::uint8_t value =
            offsets[borrowed * context_.metadata.cell_count +
                    sampling_.cells[sample]];
        return std::uint32_t{base} + value;
    }

    // TI 部分得分：样本位移 × To 端口上，借用来源的估计相对精确 T 的官方
    // 单行得分，按位移频数与 To 端口频率加权平均。
    [[nodiscard]] double target_score(const std::uint8_t* offsets,
                                      unsigned rotation, bool own_plane) const {
        const std::size_t samples = sampling_.positions.size();
        double total = 0.0;
        double weight = 0.0;
        for (std::size_t target = 0; target < sampling_.targets.size();
             ++target) {
            const AliasSampling::Target& entry = sampling_.targets[target];
            for (std::size_t sample = 0; sample < samples; ++sample) {
                const std::uint16_t exact = exact_[target * samples + sample];
                if (exact == kInf) {
                    continue;
                }
                std::uint32_t best = kInf;
                for (const auto& [slot, cost] : entry.arrivals) {
                    const std::uint32_t value = approximate_wire(
                        offsets, slot, rotation, sample, own_plane);
                    if (value < kInf) {
                        best = std::min<std::uint32_t>(best, value + cost);
                    }
                }
                const double row_weight =
                    entry.weight * sampling_.weights[sample];
                const double error =
                    std::abs(static_cast<double>(best) - exact) /
                    (exact + sampling_.line_bias[sample]);
                total += row_weight * 100.0 * (1.0 - std::tanh(4.0 * error));
                weight += row_weight;
            }
        }
        return weight > 0.0 ? total / weight : 0.0;
    }

    const Context& context_;
    std::uint8_t* payload_;
    const AliasSampling& sampling_;
    WireSearch search_;
    std::vector<std::uint16_t> groups_;       // [group][D]，本端口的平面
    std::vector<std::uint16_t> interleaved_;  // [D][group]
    std::vector<std::uint8_t> offset_;        // [D] 截断到 uint8 的偏移
    std::vector<float> weight_;         // [D] 拟合权重，不可达为 0
    std::vector<std::uint16_t> plane_;  // 已载入候选的解码平面 [D][lane]
    std::uint16_t loaded_{kTiMissing};
    std::vector<std::uint16_t> exact_;  // [target][sample] 本端口的精确 T
};

// 在 threads 个线程里对 [0, count) 逐个调用 task（每线程一个 make 出的
// 工作对象）；任一任务抛出异常时尽快停止并重新抛出。
template <typename Make, typename Task>
void parallel_for(std::size_t count, unsigned threads, Make make, Task task) {
    std::atomic<std::size_t> next{0};
    std::mutex mutex;
    std::exception_ptr error;
    const auto worker = [&] {
        try {
            auto state = make();
            for (std::size_t index = next++; index < count; index = next++) {
                task(state, index);
            }
        } catch (...) {
            const std::lock_guard lock(mutex);
            error = std::current_exception();
            next = count;
        }
    };
    std::vector<std::thread> pool;
    for (unsigned index = 0; index < std::max(1U, threads); ++index) {
        pool.emplace_back(worker);
    }
    for (std::thread& thread : pool) {
        thread.join();
    }
    if (error) {
        std::rethrow_exception(error);
    }
}

// 偏移表的残差与可逆差分（ti_format.hpp）：借用来源挑选用完原值之后整体
// 做一次。先把残差表减去基表（基表仍是绝对值），再对其余表做单元差分。
void encode_offsets(const Context& context, std::uint8_t* payload,
                    std::span<const std::uint16_t> bases,
                    std::span<const std::uint16_t> rotations) {
    const std::size_t cells = context.metadata.cell_count;
    const auto row = [&](std::size_t table, std::size_t slot) {
        return payload + context.layout.offsets +
               table * context.layout.offset_bytes + slot * cells;
    };
    for (std::size_t table = 0; table < bases.size(); ++table) {
        if (bases[table] == kTiNoBase) {
            continue;
        }
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            std::uint8_t* const own = row(table, slot);
            const std::uint8_t* const base =
                row(bases[table], ti_rotated_slot(slot, rotations[table]));
            for (std::size_t cell = 0; cell < cells; ++cell) {
                own[cell] = static_cast<std::uint8_t>(own[cell] - base[cell]);
            }
        }
    }
    const TiPredictors predictors = ti_offset_predictors(
        context.metadata, ti_cell_map(context.metadata, context.distance_bin));
    std::vector<std::uint8_t> original(cells);
    std::vector<std::uint8_t> partial(cells);
    for (std::size_t table = 0; table < bases.size(); ++table) {
        if (bases[table] != kTiNoBase) {
            continue;
        }
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            std::uint8_t* const values = row(table, slot);
            std::copy(values, values + cells, original.begin());
            for (std::size_t cell = 0; cell < cells; ++cell) {
                const std::uint16_t y = predictors.y[cell];
                partial[cell] = static_cast<std::uint8_t>(
                    original[cell] - (y == kTiNoCell ? 0U : original[y]));
            }
            for (std::size_t cell = 0; cell < cells; ++cell) {
                const std::uint16_t bin = predictors.bin[cell];
                values[cell] = static_cast<std::uint8_t>(
                    partial[cell] - (bin == kTiNoCell ? 0U : partial[bin]));
            }
        }
    }
}

// 平面表的残差（行差分域）与字节拆分：残差表先减去基表（基表自身没有
// 基表，此时仍未改动），然后逐表拆成低 / 高字节两段。
void encode_planes(const Context& context, std::uint8_t* payload,
                   std::span<const std::uint16_t> bases,
                   std::span<const std::uint16_t> rotations) {
    const std::size_t values = context.layout.plane_values;
    const auto bytes_of = [&](std::size_t table) {
        return payload + context.layout.planes +
               table * values * sizeof(std::uint16_t);
    };
    const auto load = [&](std::size_t table, std::vector<std::uint16_t>& out) {
        const std::uint8_t* const bytes = bytes_of(table);
        for (std::size_t index = 0; index < values; ++index) {
            out[index] = static_cast<std::uint16_t>(
                bytes[2U * index] | (bytes[2U * index + 1U] << 8U));
        }
    };
    std::vector<std::uint16_t> own(values);
    std::vector<std::uint16_t> base(values);
    for (std::size_t table = 0; table < bases.size(); ++table) {
        if (bases[table] == kTiNoBase) {
            continue;
        }
        load(table, own);
        load(bases[table], base);
        ti_apply_plane_base(own, base, rotations[table], false);
        for (std::size_t index = 0; index < values; ++index) {
            store_u16(bytes_of(table) + index * sizeof(std::uint16_t),
                      own[index]);
        }
    }
    for (std::size_t table = 0; table < bases.size(); ++table) {
        load(table, own);
        ti_split_plane_bytes(own, bytes_of(table));
    }
}

void write_small_sections(const Context& context, std::uint8_t* payload) {
    const TiLayout& layout = context.layout;
    const auto store_all = [payload](std::size_t offset, auto&& values) {
        std::size_t index = 0;
        for (const auto value : values) {
            store_u16(payload + offset + index * sizeof(std::uint16_t),
                      static_cast<std::uint16_t>(value));
            ++index;
        }
    };
    store_all(layout.wire_slot, context.wire_slot);
    store_all(layout.distance_bin, context.distance_bin);
    std::vector<std::uint16_t> blocks;
    for (const GapBlock& block : context.architecture.gap_blocks()) {
        const auto flags = static_cast<std::uint16_t>(
            (block.horizontal_crossable ? kTiBlockHorizontal : 0U) |
            (block.vertical_crossable ? kTiBlockVertical : 0U));
        blocks.insert(blocks.end(),
                      {block.left, block.right, block.lower, block.upper, flags,
                       block.horizontal_cross_delay, block.vertical_cross_delay,
                       std::uint16_t{0}});
    }
    store_all(layout.blocks, blocks);
    store_all(layout.arrivals, context.arrivals);
}

// A/B 双胞胎：同一拓扑类别、只经自身 Net 离开、Net 位移与到达端口的 lane
// 都相同的恰好两个端口（本架构为 ZS?A[k] 与 ZS?B[k]）。返回 [port] -> 另一
// 方，没有时为 kInvalidPortId。
[[nodiscard]] std::vector<PortId> twin_ports(const Architecture& architecture,
                                             const CalibrationClasses& classes,
                                             std::span<const PortId> ports) {
    std::map<std::array<int, 4>, std::vector<PortId>> groups;
    for (const PortId port : ports) {
        const std::optional<std::uint16_t> wire = architecture.net_index(port);
        if (!wire || !architecture.outgoing_arcs(port).empty()) {
            continue;
        }
        const NetTemplate& net = architecture.nets()[*wire];
        groups[{static_cast<int>(classes.ports[port]), net.delta_x, net.delta_y,
                lane_group(architecture.port(net.to).name, *wire)}]
            .push_back(port);
    }
    std::vector<PortId> twin(architecture.port_count(), kInvalidPortId);
    for (const auto& [key, members] : groups) {
        if (members.size() == 2U) {
            twin[members[0]] = members[1];
            twin[members[1]] = members[0];
        }
    }
    return twin;
}

}  // namespace

std::vector<std::uint8_t> build_ti_image(const Architecture& architecture,
                                         std::span<const PortId> from_ports,
                                         std::span<const PortId> extra_ports,
                                         std::span<const double> to_weight,
                                         const TiBuildOptions& options) {
    const CalibrationClasses classes = calibration_classes(architecture);
    const std::size_t port_count = architecture.port_count();
    // 每个端口的角色：公开 From 端口建完整的表；extra 只取与某个 From 端口
    // 同类、自身不是 From 端口的端口。
    enum class Role : std::uint8_t { kNone, kSeen, kFull, kHybrid, kAlias };
    std::vector<Role> role(port_count, Role::kNone);
    std::vector<bool> seen_class(classes.count, false);
    for (const PortId port : from_ports) {
        if (port >= port_count) {
            throw DataError("TI From port is out of range");
        }
        role[port] = Role::kSeen;
        seen_class[classes.ports[port]] = true;
    }
    std::vector<PortId> candidates(from_ports.begin(), from_ports.end());
    for (const PortId port : extra_ports) {
        if (port < port_count && role[port] == Role::kNone &&
            seen_class[classes.ports[port]]) {
            role[port] = Role::kHybrid;
            candidates.push_back(port);
        }
    }
    std::sort(candidates.begin(), candidates.end());
    const std::vector<PortId> twin =
        twin_ports(architecture, classes, candidates);
    for (const PortId port : candidates) {
        if (role[port] != Role::kHybrid) {
            continue;
        }
        if (options.extra == TiExtraMode::kOwn ||
            (options.extra == TiExtraMode::kHybrid &&
             twin[port] != kInvalidPortId && role[twin[port]] == Role::kSeen)) {
            role[port] = Role::kFull;
        } else if (options.extra == TiExtraMode::kAlias) {
            role[port] = Role::kAlias;
        }
    }

    // 表序号按端口号递增：有平面表的是除别名外的全部端口，有偏移表的是
    // 公开端口与完整表端口。
    std::vector<std::size_t> plane_of(port_count, kNoTable);
    std::vector<std::size_t> offset_of(port_count, kNoTable);
    std::vector<PortId> plane_ports;
    std::vector<PortId> offset_ports;
    for (const PortId port : candidates) {
        if (role[port] != Role::kAlias) {
            plane_of[port] = plane_ports.size();
            plane_ports.push_back(port);
        }
        if (role[port] == Role::kSeen || role[port] == Role::kFull) {
            offset_of[port] = offset_ports.size();
            offset_ports.push_back(port);
        }
    }
    // 双胞胎两方都有某种表时，一方存成对另一方的残差：公开的一方作基表，
    // 两方都公开（或都不公开）时端口号小的作基表。
    const auto residual_bases = [&](std::span<const PortId> ports,
                                    std::span<const std::size_t> index) {
        std::vector<std::uint16_t> bases(ports.size(), kTiNoBase);
        for (std::size_t table = 0; table < ports.size(); ++table) {
            const PortId port = ports[table];
            const PortId other = twin[port];
            if (other == kInvalidPortId || index[other] == kNoTable) {
                continue;
            }
            const bool port_seen = role[port] == Role::kSeen;
            const bool other_seen = role[other] == Role::kSeen;
            if ((other_seen && !port_seen) ||
                (other_seen == port_seen && other < port)) {
                bases[table] = static_cast<std::uint16_t>(index[other]);
            }
        }
        return bases;
    };
    const std::vector<std::uint16_t> plane_bases =
        residual_bases(plane_ports, plane_of);
    // 双胞胎的轮换为 0（同一 lane）。
    const std::vector<std::uint16_t> plane_rotations(plane_ports.size(), 0);
    // 混合端口中自己拟合偏移收益最大的 extra_full 个也建偏移表（排在其余
    // 偏移表之后），借用来源挑选之后才确定是哪几个。
    const std::size_t full_count = offset_ports.size();
    const std::size_t promoted =
        options.extra == TiExtraMode::kHybrid
            ? std::min<std::size_t>(
                  options.extra_full,
                  static_cast<std::size_t>(
                      std::count(role.begin(), role.end(), Role::kHybrid)))
            : 0U;

    const Context context = make_context(architecture,
                                         {.planes = plane_ports.size(),
                                          .offsets = full_count + promoted,
                                          .sources = candidates.size()},
                                         options.cells);
    const TiLayout& layout = context.layout;
    const auto count_role = [&](Role wanted) {
        return std::count_if(candidates.begin(), candidates.end(),
                             [&](PortId port) { return role[port] == wanted; });
    };
    if (options.verbose) {
        std::cerr << "ti_tables: " << count_role(Role::kSeen)
                  << " public From ports, " << count_role(Role::kFull)
                  << " full, " << count_role(Role::kHybrid) << " hybrid, "
                  << count_role(Role::kAlias) << " alias; "
                  << plane_ports.size() << " plane tables ("
                  << std::count_if(
                         plane_bases.begin(), plane_bases.end(),
                         [](std::uint16_t base) { return base != kTiNoBase; })
                  << " residual), " << full_count + promoted
                  << " offset tables (" << promoted << " for hybrid ports), "
                  << context.metadata.cell_count << " far cells, image "
                  << kTiHeaderBytes + layout.total << " bytes\n";
    }
    std::vector<std::uint8_t> image(kTiHeaderBytes + layout.total, 0);
    std::uint8_t* const payload = image.data() + kTiHeaderBytes;
    write_small_sections(context, payload);

    // 先建完整的表（借用来源要用到它们的偏移与平面），再建混合 / 别名端口。
    const AliasSampling sampling = make_alias_sampling(context, to_weight);
    std::mutex mutex;
    std::size_t done = 0;
    parallel_for(
        offset_ports.size(), options.threads,
        [&] { return PortWorker(context, payload, sampling); },
        [&](PortWorker& worker, std::size_t index) {
            const PortId port = offset_ports[index];
            worker.build(port, plane_of[port], index);
            const std::lock_guard lock(mutex);
            ++done;
            if (options.verbose) {
                std::cerr << "ti_tables: " << done << " / "
                          << offset_ports.size() << " full tables\n";
            }
        });
    std::vector<PortId> borrowers;
    for (const PortId port : candidates) {
        if (role[port] == Role::kHybrid || role[port] == Role::kAlias) {
            borrowers.push_back(port);
        }
    }
    // 借用来源的候选：同类、有偏移表的端口（别名还需要平面表）。
    const auto mates_of = [&](PortId port) {
        std::vector<Mate> mates;
        for (const PortId mate : offset_ports) {
            if (classes.ports[mate] == classes.ports[port] &&
                plane_of[mate] != kNoTable) {
                mates.push_back({static_cast<std::uint16_t>(plane_of[mate]),
                                 static_cast<std::uint16_t>(offset_of[mate])});
            }
        }
        return mates;
    };
    std::vector<std::array<std::uint16_t, kTiSourceFields>> fields(port_count);
    // 混合端口自己拟合的偏移与相对借用来源的得分收益。
    std::vector<std::vector<std::uint8_t>> own_offsets(borrowers.size());
    std::vector<double> gains(borrowers.size(), 0.0);
    for (const PortId port : candidates) {
        if (role[port] == Role::kSeen || role[port] == Role::kFull) {
            fields[port] = {port, static_cast<std::uint16_t>(plane_of[port]), 0,
                            static_cast<std::uint16_t>(offset_of[port]), 0};
        }
    }
    done = 0;
    parallel_for(
        borrowers.size(), options.threads,
        [&] { return PortWorker(context, payload, sampling); },
        [&](PortWorker& worker, std::size_t index) {
            const PortId port = borrowers[index];
            const bool hybrid = role[port] == Role::kHybrid;
            const std::vector<Mate> mates = mates_of(port);
            if (mates.empty()) {
                throw DataError("TI port has no same-class table to borrow");
            }
            if (hybrid) {
                worker.build(port, plane_of[port], kNoTable);
            }
            const BorrowChoice choice = worker.choose(port, mates, hybrid);
            const Mate& mate = mates[choice.mate];
            double own_score = 0.0;
            if (hybrid && promoted != 0U) {
                own_score = worker.own_offsets(own_offsets[index]);
            }
            const std::lock_guard lock(mutex);
            gains[index] = own_score - choice.score;
            fields[port] = {port,
                            hybrid ? static_cast<std::uint16_t>(plane_of[port])
                                   : mate.plane,
                            hybrid ? std::uint16_t{0} : choice.rotation,
                            mate.offset, choice.rotation};
            ++done;
            if (options.verbose) {
                std::cerr << "ti_tables: " << (hybrid ? "hybrid " : "alias ")
                          << done << " / " << borrowers.size() << ' '
                          << architecture.port(port).name << " <- "
                          << architecture.port(offset_ports[mate.offset]).name
                          << " rotation " << choice.rotation << " score "
                          << choice.score;
                if (hybrid && promoted != 0U) {
                    std::cerr << ", own offsets " << own_score;
                }
                std::cerr << '\n';
            }
        });
    {
        std::vector<std::size_t> order;
        for (std::size_t index = 0; index < borrowers.size(); ++index) {
            if (role[borrowers[index]] == Role::kHybrid) {
                order.push_back(index);
            }
        }
        std::stable_sort(order.begin(), order.end(),
                         [&](std::size_t left, std::size_t right) {
                             return gains[left] > gains[right];
                         });
        for (std::size_t rank = 0; rank < promoted; ++rank) {
            const std::size_t index = order[rank];
            const PortId port = borrowers[index];
            const std::size_t table = offset_ports.size();
            offset_of[port] = table;
            offset_ports.push_back(port);
            std::copy(own_offsets[index].begin(), own_offsets[index].end(),
                      payload + layout.offsets + table * layout.offset_bytes);
            fields[port][3] = static_cast<std::uint16_t>(table);
            fields[port][4] = 0;
            if (options.verbose) {
                std::cerr << "ti_tables: own offsets for "
                          << architecture.port(port).name << " (gain "
                          << gains[index] << ")\n";
            }
        }
    }
    const std::vector<std::uint16_t> offset_bases =
        residual_bases(offset_ports, offset_of);
    const std::vector<std::uint16_t> offset_rotations(offset_ports.size(), 0);

    encode_offsets(context, payload, offset_bases, offset_rotations);
    encode_planes(context, payload, plane_bases, plane_rotations);
    const auto store_fields = [payload](std::size_t offset,
                                        std::span<const std::uint16_t> values) {
        for (std::size_t index = 0; index < values.size(); ++index) {
            store_u16(payload + offset + index * sizeof(std::uint16_t),
                      values[index]);
        }
    };
    for (std::size_t index = 0; index < candidates.size(); ++index) {
        store_fields(
            layout.sources + index * kTiSourceFields * sizeof(std::uint16_t),
            fields[candidates[index]]);
    }
    for (std::size_t table = 0; table < plane_ports.size(); ++table) {
        store_fields(layout.plane_tables +
                         table * kTiTableFields * sizeof(std::uint16_t),
                     std::array<std::uint16_t, kTiTableFields>{
                         plane_ports[table], plane_bases[table],
                         plane_rotations[table]});
    }
    for (std::size_t table = 0; table < offset_ports.size(); ++table) {
        store_fields(layout.offset_tables +
                         table * kTiTableFields * sizeof(std::uint16_t),
                     std::array<std::uint16_t, kTiTableFields>{
                         offset_ports[table], offset_bases[table],
                         offset_rotations[table]});
    }

    TiMetadata metadata = context.metadata;
    metadata.payload_bytes = layout.total;
    metadata.payload_checksum = lookahead_checksum(
        std::span<const std::uint8_t>(payload, layout.total));
    const std::vector<std::uint8_t> header = serialize_ti_header(metadata);
    std::copy(header.begin(), header.end(), image.begin());
    return image;
}

}  // namespace vtr_exact
