#include "vtr_exact/architecture.hpp"

// 从 SRB_*.json 构建路由图：Port/Inst、Gap Line/Block、Arc CSR、Net 解析。
// 仅构建工具与测试链接本翻译单元；正式 estimate 加载 architecture.bin。

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <unordered_set>

namespace vtr_exact {
namespace {

using Json = nlohmann::json;

[[nodiscard]] std::string read_text(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw DataError(path.string() + ": cannot open JSON file");
    }
    return {std::istreambuf_iterator<char>(input),
            std::istreambuf_iterator<char>()};
}

[[nodiscard]] Json parse_json(std::string_view text,
                              const std::filesystem::path& path) {
    try {
        return Json::parse(text);
    } catch (const Json::exception& error) {
        throw DataError(path.string() + ": invalid JSON: " + error.what());
    }
}

[[nodiscard]] const Json& required_field(const Json& object,
                                         std::string_view key,
                                         std::string_view context) {
    if (!object.is_object()) {
        throw DataError(std::string(context) + ": expected an object");
    }
    const auto iterator = object.find(std::string(key));
    if (iterator == object.end()) {
        throw DataError(std::string(context) + ": missing field '" +
                        std::string(key) + "'");
    }
    return *iterator;
}

[[nodiscard]] const Json& required_array(const Json& object,
                                         std::string_view key,
                                         std::string_view context) {
    const Json& result = required_field(object, key, context);
    if (!result.is_array()) {
        throw DataError(std::string(context) + ": field '" + std::string(key) +
                        "' must be an array");
    }
    return result;
}

[[nodiscard]] std::string get_string(const Json& object, std::string_view key,
                                     std::string_view context) {
    const Json& value = required_field(object, key, context);
    if (!value.is_string()) {
        throw DataError(std::string(context) + ": field '" + std::string(key) +
                        "' must be a string");
    }
    return value.get<std::string>();
}

[[nodiscard]] bool get_bool(const Json& object, std::string_view key,
                            std::string_view context) {
    const Json& value = required_field(object, key, context);
    if (!value.is_boolean()) {
        throw DataError(std::string(context) + ": field '" + std::string(key) +
                        "' must be a boolean");
    }
    return value.get<bool>();
}

template <typename Integer>
[[nodiscard]] Integer get_integer(const Json& object, std::string_view key,
                                  std::string_view context, Integer minimum,
                                  Integer maximum) {
    const Json& value = required_field(object, key, context);
    if (!value.is_number_integer() && !value.is_number_unsigned()) {
        throw DataError(std::string(context) + ": field '" + std::string(key) +
                        "' must be an integer");
    }
    std::int64_t parsed{};
    try {
        parsed = value.get<std::int64_t>();
    } catch (const Json::exception&) {
        throw DataError(std::string(context) + ": field '" + std::string(key) +
                        "' is outside the supported integer range");
    }
    if (parsed < static_cast<std::int64_t>(minimum) ||
        parsed > static_cast<std::int64_t>(maximum)) {
        throw DataError(std::string(context) + ": field '" + std::string(key) +
                        "' is outside the allowed range");
    }
    return static_cast<Integer>(parsed);
}

[[nodiscard]] PortId lookup_port(
    const std::unordered_map<std::string, PortId, TransparentStringHash,
                             std::equal_to<>>& port_ids,
    const std::string& name, std::string_view context) {
    const auto iterator = port_ids.find(name);
    if (iterator == port_ids.end()) {
        throw DataError(std::string(context) + ": unknown port '" + name + "'");
    }
    return iterator->second;
}

[[nodiscard]] std::string item_context(const std::filesystem::path& path,
                                       std::string_view collection,
                                       std::size_t index) {
    return path.string() + ": " + std::string(collection) + '[' +
           std::to_string(index) + ']';
}

}  // namespace

Architecture Architecture::load(
    const std::filesystem::path& architecture_directory,
    ArchitectureLoadOptions options) {
    const std::string ports =
        read_text(architecture_directory / "SRB_Port.json");
    const std::string instances =
        read_text(architecture_directory / "SRB_Inst.json");
    const std::string arcs = read_text(architecture_directory / "SRB_Arc.json");
    const std::string nets = read_text(architecture_directory / "SRB_Net.json");
    const std::string gaps = read_text(architecture_directory / "SRB_Gap.json");
    return load({ports, instances, arcs, nets, gaps}, options);
}

Architecture Architecture::load(const ArchitectureJsonBundle& json,
                                ArchitectureLoadOptions options) {
    Architecture result;

    // ---- Port ----
    const std::filesystem::path port_path = "SRB_Port.json";
    const Json port_root = parse_json(json.ports, port_path);
    const Json& port_records =
        required_array(port_root, "Port", port_path.string());
    if (port_records.size() >= kInvalidPortId) {
        throw DataError(port_path.string() + ": too many ports");
    }
    result.ports_.reserve(port_records.size());
    for (std::size_t index = 0; index < port_records.size(); ++index) {
        const std::string context = item_context(port_path, "Port", index);
        const std::string name =
            get_string(port_records[index], "Name", context);
        const std::string direction =
            get_string(port_records[index], "Direction", context);
        if (direction != "Input" && direction != "Output") {
            throw DataError(context + ": Direction must be Input or Output");
        }
        const PortId id = static_cast<PortId>(index);
        if (!result.port_ids_.emplace(name, id).second) {
            throw DataError(context + ": duplicate port '" + name + "'");
        }
        result.ports_.push_back({id, name, direction});
    }

    // ---- Inst：坐标 -> InstId ----
    const std::filesystem::path inst_path = "SRB_Inst.json";
    const Json inst_root = parse_json(json.instances, inst_path);
    const Json& inst_records =
        required_array(inst_root, "Inst", inst_path.string());
    if (inst_records.size() >= kInvalidInstId) {
        throw DataError(inst_path.string() + ": too many instances");
    }
    result.coordinate_to_instance_.assign(
        static_cast<std::size_t>(kGridWidth) * kGridHeight, kInvalidInstId);
    result.instances_.reserve(inst_records.size());
    std::unordered_set<std::string> instance_names;
    for (std::size_t index = 0; index < inst_records.size(); ++index) {
        const std::string context = item_context(inst_path, "Inst", index);
        const std::uint16_t x = get_integer<std::uint16_t>(
            inst_records[index], "x", context, 0, kGridWidth - 1);
        const std::uint16_t y = get_integer<std::uint16_t>(
            inst_records[index], "y", context, 0, kGridHeight - 1);
        const std::string name =
            get_string(inst_records[index], "name", context);
        const std::string expected = instance_name(x, y);
        if (name != expected) {
            throw DataError(context + ": instance name must be '" + expected +
                            "'");
        }
        if (!instance_names.insert(name).second) {
            throw DataError(context + ": duplicate instance '" + name + "'");
        }
        InstId& coordinate =
            result.coordinate_to_instance_[coordinate_index(x, y)];
        if (coordinate != kInvalidInstId) {
            throw DataError(context + ": duplicate coordinate");
        }
        const InstId id = static_cast<InstId>(index);
        coordinate = id;
        result.instances_.push_back({id, name, x, y});
    }

    // ---- Gap：Line 前缀和 + Block 占用图（与 Inst 互斥铺满网格）----
    const std::filesystem::path gap_path = "SRB_Gap.json";
    const Json gap_root = parse_json(json.gaps, gap_path);
    const Json& gap = required_field(gap_root, "Gap", gap_path.string());
    const Json& lines = required_array(gap, "Line", gap_path.string());
    const Json& blocks = required_array(gap, "Block", gap_path.string());
    std::vector<std::uint32_t> vertical_delay(kGridWidth, 0);
    std::vector<std::uint32_t> horizontal_delay(kGridHeight, 0);
    std::unordered_set<std::uint16_t> line_ids;
    for (std::size_t index = 0; index < lines.size(); ++index) {
        const std::string context = item_context(gap_path, "Line", index);
        const std::uint16_t id = get_integer<std::uint16_t>(
            lines[index], "id", context, 0,
            std::numeric_limits<std::uint16_t>::max());
        if (!line_ids.insert(id).second) {
            throw DataError(context + ": duplicate line id");
        }
        const std::string direction =
            get_string(lines[index], "direction", context);
        const EdgeDelay delay =
            get_integer<EdgeDelay>(lines[index], "delay", context, 0,
                                   std::numeric_limits<EdgeDelay>::max());
        std::uint32_t* accumulator = nullptr;
        if (direction == "vertical") {
            const std::uint16_t site = get_integer<std::uint16_t>(
                lines[index], "site", context, 0, kGridWidth - 2);
            accumulator = &vertical_delay[site];
        } else if (direction == "horizontal") {
            const std::uint16_t site = get_integer<std::uint16_t>(
                lines[index], "site", context, 0, kGridHeight - 2);
            accumulator = &horizontal_delay[site];
        } else {
            throw DataError(context + ": invalid line direction");
        }
        *accumulator += delay;
        if (*accumulator > std::numeric_limits<EdgeDelay>::max()) {
            throw DataError(context + ": combined line delay is too large");
        }
    }
    result.vertical_line_prefix_.resize(kGridWidth + 1U, 0);
    for (std::size_t x = 0; x < vertical_delay.size(); ++x) {
        result.vertical_line_prefix_[x + 1U] =
            result.vertical_line_prefix_[x] + vertical_delay[x];
    }
    result.horizontal_line_prefix_.resize(kGridHeight + 1U, 0);
    for (std::size_t y = 0; y < horizontal_delay.size(); ++y) {
        result.horizontal_line_prefix_[y + 1U] =
            result.horizontal_line_prefix_[y] + horizontal_delay[y];
    }

    std::vector<std::int16_t> block_at(
        static_cast<std::size_t>(kGridWidth) * kGridHeight, -1);
    std::vector<GapBlock> parsed_blocks;
    parsed_blocks.reserve(blocks.size());
    std::unordered_set<std::uint16_t> block_ids;
    for (std::size_t index = 0; index < blocks.size(); ++index) {
        const std::string context = item_context(gap_path, "Block", index);
        const std::uint16_t id = get_integer<std::uint16_t>(
            blocks[index], "id", context, 0,
            std::numeric_limits<std::uint16_t>::max());
        if (!block_ids.insert(id).second) {
            throw DataError(context + ": duplicate block id");
        }
        GapBlock block;
        block.lower = get_integer<std::uint16_t>(blocks[index], "lower",
                                                 context, 0, kGridHeight - 1);
        block.upper = get_integer<std::uint16_t>(blocks[index], "upper",
                                                 context, 0, kGridHeight - 1);
        block.left = get_integer<std::uint16_t>(blocks[index], "left", context,
                                                0, kGridWidth - 1);
        block.right = get_integer<std::uint16_t>(blocks[index], "right",
                                                 context, 0, kGridWidth - 1);
        if (block.lower > block.upper || block.left > block.right) {
            throw DataError(context + ": inverted block bounds");
        }
        block.vertical_crossable =
            get_bool(blocks[index], "vertical crossable", context);
        block.vertical_cross_delay = get_integer<EdgeDelay>(
            blocks[index], "vertical cross delay", context, 0,
            std::numeric_limits<EdgeDelay>::max());
        block.horizontal_crossable =
            get_bool(blocks[index], "horizontal crossable", context);
        block.horizontal_cross_delay = get_integer<EdgeDelay>(
            blocks[index], "horizontal cross delay", context, 0,
            std::numeric_limits<EdgeDelay>::max());
        if ((!block.vertical_crossable && block.vertical_cross_delay != 0) ||
            (!block.horizontal_crossable &&
             block.horizontal_cross_delay != 0)) {
            throw DataError(context + ": non-crossable block has a delay");
        }
        const auto block_index = static_cast<std::int16_t>(index);
        for (std::uint16_t y = block.lower; y <= block.upper; ++y) {
            for (std::uint16_t x = block.left; x <= block.right; ++x) {
                std::int16_t& slot = block_at[coordinate_index(x, y)];
                if (slot >= 0) {
                    throw DataError(context + ": overlapping blocks");
                }
                slot = block_index;
            }
        }
        parsed_blocks.push_back(block);
    }
    for (std::uint16_t y = 0; y < kGridHeight; ++y) {
        for (std::uint16_t x = 0; x < kGridWidth; ++x) {
            const std::size_t index = coordinate_index(x, y);
            const bool instance_present =
                result.coordinate_to_instance_[index] != kInvalidInstId;
            const bool block_present = block_at[index] >= 0;
            if (instance_present == block_present) {
                throw DataError(
                    gap_path.string() + ": grid coverage mismatch at (" +
                    std::to_string(x) + ',' + std::to_string(y) + ')');
            }
        }
    }

    // ---- Arc：出边 CSR + 入边 CSR ----
    const std::filesystem::path arc_path = "SRB_Arc.json";
    const Json arc_root = parse_json(json.arcs, arc_path);
    const Json& arcs = required_array(arc_root, "Arcs", arc_path.string());
    std::vector<std::vector<ArcEdge>> outgoing(result.ports_.size());
    for (std::size_t index = 0; index < arcs.size(); ++index) {
        const std::string context = item_context(arc_path, "Arcs", index);
        const PortId from =
            lookup_port(result.port_ids_,
                        get_string(arcs[index], "from", context), context);
        const PortId to = lookup_port(
            result.port_ids_, get_string(arcs[index], "to", context), context);
        const EdgeDelay delay =
            get_integer<EdgeDelay>(arcs[index], "delay", context, 0,
                                   std::numeric_limits<EdgeDelay>::max());
        outgoing[from].push_back({to, delay});
    }
    result.arc_offsets_.resize(result.ports_.size() + 1U);
    for (std::size_t port = 0; port < outgoing.size(); ++port) {
        result.arc_offsets_[port] =
            static_cast<std::uint32_t>(result.arc_edges_.size());
        result.arc_edges_.insert(result.arc_edges_.end(),
                                 outgoing[port].begin(), outgoing[port].end());
    }
    result.arc_offsets_.back() =
        static_cast<std::uint32_t>(result.arc_edges_.size());

    result.incoming_arc_offsets_.assign(result.ports_.size() + 1U, 0);
    for (PortId from = 0; from < result.ports_.size(); ++from) {
        for (const ArcEdge& edge : result.outgoing_arcs(from)) {
            ++result.incoming_arc_offsets_[edge.to + 1U];
        }
    }
    for (std::size_t index = 1; index < result.incoming_arc_offsets_.size();
         ++index) {
        result.incoming_arc_offsets_[index] +=
            result.incoming_arc_offsets_[index - 1U];
    }
    result.incoming_arc_edges_.resize(result.arc_edges_.size());
    std::vector<std::uint32_t> arc_cursor = result.incoming_arc_offsets_;
    for (PortId from = 0; from < result.ports_.size(); ++from) {
        for (const ArcEdge& edge : result.outgoing_arcs(from)) {
            result.incoming_arc_edges_[arc_cursor[edge.to]++] = {from,
                                                                 edge.delay};
        }
    }

    // ---- Net 模板 + 按 Inst 解析实际目标/延时 ----
    const std::filesystem::path net_path = "SRB_Net.json";
    const Json net_root = parse_json(json.nets, net_path);
    const Json& nets = required_array(net_root, "Nets", net_path.string());
    if (nets.size() >= std::numeric_limits<std::uint16_t>::max()) {
        throw DataError(net_path.string() + ": too many nets");
    }
    result.net_index_by_port_.assign(result.ports_.size(),
                                     std::numeric_limits<std::uint16_t>::max());
    for (std::size_t index = 0; index < nets.size(); ++index) {
        const std::string context = item_context(net_path, "Nets", index);
        const PortId from =
            lookup_port(result.port_ids_,
                        get_string(nets[index], "from", context), context);
        const PortId to = lookup_port(
            result.port_ids_, get_string(nets[index], "to", context), context);
        const std::int16_t dx =
            get_integer<std::int16_t>(nets[index], "delta x", context,
                                      std::numeric_limits<std::int16_t>::min(),
                                      std::numeric_limits<std::int16_t>::max());
        const std::int16_t dy =
            get_integer<std::int16_t>(nets[index], "delta y", context,
                                      std::numeric_limits<std::int16_t>::min(),
                                      std::numeric_limits<std::int16_t>::max());
        if ((dx == 0) == (dy == 0)) {
            throw DataError(context +
                            ": net must be non-zero and axis-aligned");
        }
        if (result.net_index_by_port_[from] !=
            std::numeric_limits<std::uint16_t>::max()) {
            throw DataError(context + ": duplicate net source");
        }
        result.net_index_by_port_[from] = static_cast<std::uint16_t>(index);
        result.nets_.push_back({from, to, dx, dy});
    }

    result.net_target_offsets_.assign(result.ports_.size() + 1U, 0);
    for (const NetTemplate& net : result.nets_) {
        ++result.net_target_offsets_[net.to + 1U];
    }
    for (std::size_t index = 1; index < result.net_target_offsets_.size();
         ++index) {
        result.net_target_offsets_[index] +=
            result.net_target_offsets_[index - 1U];
    }
    result.net_target_indices_.resize(result.nets_.size());
    std::vector<std::uint32_t> target_cursor = result.net_target_offsets_;
    for (std::size_t index = 0; index < result.nets_.size(); ++index) {
        result.net_target_indices_[target_cursor[result.nets_[index].to]++] =
            static_cast<std::uint16_t>(index);
    }

    const std::size_t resolved_count =
        result.instances_.size() * result.nets_.size();
    result.resolved_nets_.assign(resolved_count, kInvalidResolvedNet);
    std::size_t valid_net_count = 0;
    // 沿模板步进：累加 Line 延时，穿过可跨越 Block 时加 cross delay。
    for (const Instance& instance : result.instances_) {
        for (std::size_t net_index = 0; net_index < result.nets_.size();
             ++net_index) {
            const NetTemplate& net = result.nets_[net_index];
            const bool horizontal = net.delta_y == 0;
            const int step_x = (net.delta_x > 0) - (net.delta_x < 0);
            const int step_y = (net.delta_y > 0) - (net.delta_y < 0);
            int remaining = std::abs(static_cast<int>(net.delta_x)) +
                            std::abs(static_cast<int>(net.delta_y));
            int x = instance.x;
            int y = instance.y;
            std::uint32_t extra_delay = 0;
            std::int16_t active_crossable_block = -1;
            bool valid = true;
            while (remaining > 0) {
                const int next_x = x + step_x;
                const int next_y = y + step_y;
                if (next_x < 0 || next_x >= kGridWidth || next_y < 0 ||
                    next_y >= kGridHeight) {
                    valid = false;
                    break;
                }
                if (horizontal) {
                    extra_delay += vertical_delay[static_cast<std::size_t>(
                        std::min(x, next_x))];
                } else {
                    extra_delay += horizontal_delay[static_cast<std::size_t>(
                        std::min(y, next_y))];
                }
                const std::int16_t block_index = block_at[coordinate_index(
                    static_cast<std::uint16_t>(next_x),
                    static_cast<std::uint16_t>(next_y))];
                if (block_index >= 0) {
                    const GapBlock& block =
                        parsed_blocks[static_cast<std::size_t>(block_index)];
                    const bool crossable = horizontal
                                               ? block.horizontal_crossable
                                               : block.vertical_crossable;
                    if (crossable) {
                        if (active_crossable_block != block_index) {
                            extra_delay += horizontal
                                               ? block.horizontal_cross_delay
                                               : block.vertical_cross_delay;
                        }
                        active_crossable_block = block_index;
                    } else {
                        active_crossable_block = -1;
                        --remaining;
                        if (remaining == 0) {
                            valid = false;
                            break;
                        }
                    }
                } else {
                    active_crossable_block = -1;
                    --remaining;
                }
                if (extra_delay > std::numeric_limits<EdgeDelay>::max()) {
                    throw DataError(net_path.string() +
                                    ": resolved net delay is too large");
                }
                x = next_x;
                y = next_y;
            }
            if (!valid) {
                continue;
            }
            const InstId target =
                result.coordinate_to_instance_[coordinate_index(
                    static_cast<std::uint16_t>(x),
                    static_cast<std::uint16_t>(y))];
            if (target == kInvalidInstId) {
                continue;
            }
            // 打包：高 16 位 delay，低 16 位目标 InstId。
            result.resolved_nets_[static_cast<std::size_t>(instance.id) *
                                      result.nets_.size() +
                                  net_index] = (extra_delay << 16U) | target;
            ++valid_net_count;
        }
    }
    result.valid_net_count_ = valid_net_count;
    result.gap_blocks_ = std::move(parsed_blocks);
    result.build_query_indexes();
    result.populate_reverse_nets(options);
    return result;
}

}  // namespace vtr_exact
