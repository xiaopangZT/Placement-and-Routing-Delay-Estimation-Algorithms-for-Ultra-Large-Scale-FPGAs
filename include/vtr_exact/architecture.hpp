#pragma once

// 架构图：从 JSON 或预解析 architecture.bin 加载 Port/Inst/Arc/Net/Gap。
// 节点编码：index = inst * port_count + port。

#include <filesystem>
#include <functional>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "vtr_exact/types.hpp"

namespace vtr_exact {

struct Port {
    PortId id{kInvalidPortId};
    std::string name;
    std::string direction;  // "Input" / "Output"
};

struct Instance {
    InstId id{kInvalidInstId};
    std::string name;  // 形如 SRB_x_y
    std::uint16_t x{};
    std::uint16_t y{};
};

// 同一 Inst 内的端口跳转（SRB_Arc）。
struct ArcEdge {
    PortId to{kInvalidPortId};
    EdgeDelay delay{};
};

struct IncomingArcEdge {
    PortId from{kInvalidPortId};
    EdgeDelay delay{};
};

struct IncomingNetEdge {
    InstId from{kInvalidInstId};
    EdgeDelay delay{};
};

// Net 模板：从某端口沿 (delta_x, delta_y) 轴对齐走到另一端口。
struct NetTemplate {
    PortId from{kInvalidPortId};
    PortId to{kInvalidPortId};
    std::int16_t delta_x{};
    std::int16_t delta_y{};
};

// Gap 中的障碍块：可跨越时额外计 cross delay。
struct GapBlock {
    std::uint16_t lower{};
    std::uint16_t upper{};
    std::uint16_t left{};
    std::uint16_t right{};
    bool vertical_crossable{};
    EdgeDelay vertical_cross_delay{};
    bool horizontal_crossable{};
    EdgeDelay horizontal_cross_delay{};
};

// 离线构建工具用的 JSON 视图；正式 estimate 加载 architecture.bin。
struct ArchitectureJsonBundle {
    std::string_view ports;
    std::string_view instances;
    std::string_view arcs;
    std::string_view nets;
    std::string_view gaps;
};

struct ArchitectureLoadOptions {
    // estimate 模式可不建反向 Net 索引；双向 Dijkstra 校验需要 true。
    bool build_reverse_graph = true;
    // Architecture::load：为假时不对载荷求校验和，指纹直接取镜像头里构建期
    // 写入的值，不按图数据重算（约省 0.1 s）。只用于来源已核对过的镜像，
    // 例如嵌入镜像（decompress_image 核对帧的校验和）。
    bool verify_payload = true;
};

// 支持 string_view 查找，避免临时 string。
struct TransparentStringHash {
    using is_transparent = void;

    std::size_t operator()(std::string_view value) const noexcept {
        return std::hash<std::string_view>{}(value);
    }
    std::size_t operator()(const std::string& value) const noexcept {
        return std::hash<std::string_view>{}(value);
    }
};

class Architecture {
public:
    static constexpr std::uint16_t kGridWidth = 120;
    static constexpr std::uint16_t kGridHeight = 550;

    [[nodiscard]] static Architecture load(
        const std::filesystem::path& architecture_directory,
        ArchitectureLoadOptions options = {});
    [[nodiscard]] static Architecture load(
        const ArchitectureJsonBundle& json,
        ArchitectureLoadOptions options = {});
    [[nodiscard]] static Architecture load(
        std::span<const std::uint8_t> image,
        ArchitectureLoadOptions options = {});

    [[nodiscard]] std::vector<std::uint8_t> serialize() const;

    [[nodiscard]] std::size_t port_count() const noexcept {
        return ports_.size();
    }
    [[nodiscard]] std::size_t instance_count() const noexcept {
        return instances_.size();
    }
    [[nodiscard]] std::size_t node_count() const noexcept {
        return instances_.size() * ports_.size();
    }
    [[nodiscard]] std::size_t arc_count() const noexcept {
        return arc_edges_.size();
    }
    [[nodiscard]] std::size_t net_count() const noexcept {
        return nets_.size();
    }
    [[nodiscard]] std::size_t valid_net_count() const noexcept {
        return valid_net_count_;
    }
    [[nodiscard]] bool has_reverse_graph() const noexcept {
        return !incoming_net_offsets_.empty();
    }
    // 加载时算一次并缓存（前瞻表与 TI 表加载时都要核对）。
    [[nodiscard]] std::uint64_t fingerprint() const noexcept {
        return fingerprint_;
    }

    [[nodiscard]] const Port& port(PortId id) const;
    [[nodiscard]] const Instance& instance(InstId id) const;
    [[nodiscard]] std::span<const Instance> instances() const noexcept {
        return instances_;
    }
    // 热路径读紧凑坐标表（x | y << 16），避免触及含 std::string 的 Instance。
    [[nodiscard]] std::uint16_t x_of(InstId id) const noexcept {
        return static_cast<std::uint16_t>(packed_coordinates_[id] & 0xFFFFU);
    }
    [[nodiscard]] std::uint16_t y_of(InstId id) const noexcept {
        return static_cast<std::uint16_t>(packed_coordinates_[id] >> 16U);
    }
    // 坐标处的实例；坐标必须在网格内，没有实例（Gap Block）时为
    // kInvalidInstId。
    [[nodiscard]] InstId instance_at(std::uint16_t x,
                                     std::uint16_t y) const noexcept {
        return coordinate_to_instance_[coordinate_index(x, y)];
    }
    // pin 文本 <-> Node；encode/decode 做范围检查，*_unchecked 供热路径使用。
    // parse_pin 先走无分配快路径，任何异常形式都交给完整校验路径报错。
    [[nodiscard]] Node parse_pin(std::string_view pin) const;
    // 快路径：解析 [begin, end) 开头的规范 pin，端口名在 delimiter 或 end
    // 处结束，成功时 stop 指向该位置；任何异常形式返回 false（不报错）。
    [[nodiscard]] bool try_parse_pin_until(const char* begin, const char* end,
                                           char delimiter, Node& node,
                                           const char*& stop) const noexcept;
    [[nodiscard]] std::string format_pin(Node node) const;
    [[nodiscard]] NodeIndex encode(Node node) const;
    [[nodiscard]] Node decode(NodeIndex index) const;
    [[nodiscard]] NodeIndex encode_unchecked(Node node) const noexcept {
        return static_cast<NodeIndex>(
            static_cast<std::size_t>(node.inst) * ports_.size() + node.port);
    }
    [[nodiscard]] Node decode_unchecked(NodeIndex index) const noexcept {
        return {static_cast<InstId>(index / ports_.size()),
                static_cast<PortId>(index % ports_.size())};
    }

    [[nodiscard]] std::span<const ArcEdge> outgoing_arcs(PortId port) const;
    [[nodiscard]] std::span<const IncomingArcEdge> incoming_arcs(
        PortId port) const;
    [[nodiscard]] std::span<const NetTemplate> nets() const noexcept {
        return nets_;
    }
    // JSON 加载时保留；architecture.bin 运行时为空。
    [[nodiscard]] std::span<const GapBlock> gap_blocks() const noexcept {
        return gap_blocks_;
    }
    [[nodiscard]] std::optional<std::uint16_t> net_index(
        PortId source_port) const;
    [[nodiscard]] std::optional<GraphEdge> outgoing_net(Node node) const;
    // 热路径版本：node 必须合法；该位置没有有效 Net 时返回 false。
    [[nodiscard]] bool resolved_net(Node node, GraphEdge& edge) const noexcept {
        const std::uint16_t net_index = net_index_by_port_[node.port];
        if (net_index == std::numeric_limits<std::uint16_t>::max()) {
            return false;
        }
        const std::uint32_t encoded =
            resolved_nets_[static_cast<std::size_t>(node.inst) * nets_.size() +
                           net_index];
        const InstId target = static_cast<InstId>(encoded & 0xFFFFU);
        if (target == kInvalidInstId) {
            return false;
        }
        edge = {{target, nets_[net_index].to},
                static_cast<EdgeDelay>(encoded >> 16U),
                EdgeKind::kNet};
        return true;
    }
    // Gap Line 前缀和：曼哈顿路径上的线延时（不含 Net 额外代价）。
    [[nodiscard]] TotalDelay line_delay(Node from, Node to) const;
    [[nodiscard]] TotalDelay line_delay(std::uint16_t from_x,
                                        std::uint16_t from_y,
                                        std::uint16_t to_x,
                                        std::uint16_t to_y) const;
    [[nodiscard]] TotalDelay line_delay_unchecked(
        std::uint16_t from_x, std::uint16_t from_y, std::uint16_t to_x,
        std::uint16_t to_y) const noexcept {
        const TotalDelay vertical =
            from_x <= to_x
                ? vertical_line_prefix_[to_x] - vertical_line_prefix_[from_x]
                : vertical_line_prefix_[from_x] - vertical_line_prefix_[to_x];
        const TotalDelay horizontal = from_y <= to_y
                                          ? horizontal_line_prefix_[to_y] -
                                                horizontal_line_prefix_[from_y]
                                          : horizontal_line_prefix_[from_y] -
                                                horizontal_line_prefix_[to_y];
        return vertical + horizontal;
    }

    // line_delay_unchecked 用的 Gap Line 前缀和（[x] / [y]，各多一项）。
    [[nodiscard]] std::span<const TotalDelay> vertical_line_prefix()
        const noexcept {
        return vertical_line_prefix_;
    }
    [[nodiscard]] std::span<const TotalDelay> horizontal_line_prefix()
        const noexcept {
        return horizontal_line_prefix_;
    }

    // 遍历 Arc 出边 +（若有）已解析的 Net 出边。
    template <typename Visitor>
    void for_each_out_edge(Node node, Visitor&& visitor) const {
        const std::uint32_t arc_begin = arc_offsets_[node.port];
        const std::uint32_t arc_end = arc_offsets_[node.port + 1U];
        for (std::uint32_t index = arc_begin; index < arc_end; ++index) {
            const ArcEdge& edge = arc_edges_[index];
            visitor(
                GraphEdge{{node.inst, edge.to}, edge.delay, EdgeKind::kArc});
        }
        const std::uint16_t net_index = net_index_by_port_[node.port];
        if (net_index == std::numeric_limits<std::uint16_t>::max()) {
            return;
        }
        // resolved_nets_ 打包：高 16 位 delay，低 16 位目标 InstId。
        const std::uint32_t encoded =
            resolved_nets_[static_cast<std::size_t>(node.inst) * nets_.size() +
                           net_index];
        const InstId target = static_cast<InstId>(encoded & 0xFFFFU);
        if (target == kInvalidInstId) {
            return;
        }
        visitor(GraphEdge{{target, nets_[net_index].to},
                          static_cast<EdgeDelay>(encoded >> 16U),
                          EdgeKind::kNet});
    }

    // 反向 Arc + 反向 Net（仅 build_reverse_graph 时可用）。
    template <typename Visitor>
    void for_each_in_edge(Node node, Visitor&& visitor) const {
        const std::uint32_t arc_begin = incoming_arc_offsets_[node.port];
        const std::uint32_t arc_end = incoming_arc_offsets_[node.port + 1U];
        for (std::uint32_t index = arc_begin; index < arc_end; ++index) {
            const IncomingArcEdge& edge = incoming_arc_edges_[index];
            visitor(IncomingGraphEdge{
                {node.inst, edge.from}, edge.delay, EdgeKind::kArc});
        }
        if (incoming_net_offsets_.empty()) {
            return;
        }
        const std::uint32_t begin = net_target_offsets_[node.port];
        const std::uint32_t end = net_target_offsets_[node.port + 1U];
        for (std::uint32_t position = begin; position < end; ++position) {
            const std::uint16_t net_index = net_target_indices_[position];
            const std::size_t slot =
                static_cast<std::size_t>(node.inst) * nets_.size() + net_index;
            for (std::uint32_t index = incoming_net_offsets_[slot];
                 index < incoming_net_offsets_[slot + 1U]; ++index) {
                const IncomingNetEdge& edge = incoming_net_edges_[index];
                visitor(IncomingGraphEdge{{edge.from, nets_[net_index].from},
                                          edge.delay,
                                          EdgeKind::kNet});
            }
        }
    }

    [[nodiscard]] std::optional<EdgeDelay> edge_delay(Node from, Node to) const;

private:
    static constexpr std::uint32_t kInvalidResolvedNet = kInvalidInstId;

    [[nodiscard]] static std::size_t coordinate_index(
        std::uint16_t x, std::uint16_t y) noexcept {
        return static_cast<std::size_t>(y) * kGridWidth + x;
    }
    [[nodiscard]] static std::string instance_name(std::uint16_t x,
                                                   std::uint16_t y);
    void populate_reverse_nets(ArchitectureLoadOptions options);
    // 已解析 Net 表与名义值的打包异或（序列化与加载各做一次，互逆）：名义值
    // 为落点在网格内时 (line(起点, 名义落点) << 16) | 名义落点的实例，否则
    // kInvalidResolvedNet。没有被 Block 或边界改变的 Net 变成 0。需要
    // instances_、nets_、coordinate_to_instance_ 与 Line 前缀和。
    void xor_nominal_nets(std::span<std::uint32_t> values) const noexcept;
    // 由 ports_ / instances_ 派生的查询索引与指纹；每个 load 路径在图数据
    // 就绪后调用。fingerprint 为假时不算指纹（调用方另行设置）。
    void build_query_indexes(bool fingerprint = true);
    [[nodiscard]] std::uint64_t compute_fingerprint() const noexcept;
    [[nodiscard]] Node parse_pin_checked(std::string_view pin) const;
    [[nodiscard]] PortId find_short_port(std::string_view name) const noexcept;
    [[nodiscard]] std::size_t short_port_hash(
        std::uint64_t word) const noexcept {
        return static_cast<std::size_t>((word * 0x9E3779B97F4A7C15ULL) >>
                                        short_port_shift_);
    }

    // 端口名不超过 8 字节时按小端打包成整数的开放寻址表。
    struct ShortPortSlot {
        std::uint64_t word{};
        PortId id{kInvalidPortId};
        std::uint8_t length{};
    };

    std::vector<Port> ports_;
    std::vector<Instance> instances_;
    std::unordered_map<std::string, PortId, TransparentStringHash,
                       std::equal_to<>>
        port_ids_;
    std::vector<InstId> coordinate_to_instance_;     // 尺寸 gridW * gridH
    std::vector<std::uint32_t> packed_coordinates_;  // [inst] = x | y << 16
    std::vector<ShortPortSlot> short_port_slots_;    // 2 的幂大小
    unsigned short_port_shift_{60};

    // CSR：arc_offsets_[p]..arc_offsets_[p+1) -> arc_edges_
    std::vector<std::uint32_t> arc_offsets_;
    std::vector<ArcEdge> arc_edges_;
    std::vector<std::uint32_t> incoming_arc_offsets_;
    std::vector<IncomingArcEdge> incoming_arc_edges_;

    std::vector<NetTemplate> nets_;
    std::vector<std::uint16_t> net_index_by_port_;  // 源端口 -> net 下标
    std::vector<std::uint32_t> net_target_offsets_;
    std::vector<std::uint16_t> net_target_indices_;
    // [inst * net_count + net] -> (delay << 16) | target_inst
    std::vector<std::uint32_t> resolved_nets_;
    std::vector<std::uint32_t> incoming_net_offsets_;
    std::vector<IncomingNetEdge> incoming_net_edges_;
    std::vector<TotalDelay> vertical_line_prefix_;    // 沿 x 方向
    std::vector<TotalDelay> horizontal_line_prefix_;  // 沿 y 方向
    std::vector<GapBlock> gap_blocks_;
    std::size_t valid_net_count_{};
    std::uint64_t fingerprint_{};
};

}  // namespace vtr_exact
