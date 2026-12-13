#include "vtr_exact/architecture.hpp"

// 架构运行时：二进制加载/序列化、pin 解析、出边查询与指纹。

#include <charconv>
#include <cstring>
#include <limits>
#include <utility>

#include "vtr_exact/architecture_format.hpp"

namespace vtr_exact {
namespace {

[[nodiscard]] std::uint16_t parse_coordinate(std::string_view text,
                                             std::string_view pin) {
    unsigned value{};
    const auto [end, error] =
        std::from_chars(text.data(), text.data() + text.size(), value);
    if (text.empty() || error != std::errc{} ||
        end != text.data() + text.size() ||
        value > std::numeric_limits<std::uint16_t>::max()) {
        throw DataError("invalid pin '" + std::string(pin) + "'");
    }
    return static_cast<std::uint16_t>(value);
}

// 端口名按小端字节打包；调用方保证 name.size() <= 8。
[[nodiscard]] std::uint64_t pack_short_name(std::string_view name) noexcept {
    std::uint64_t word = 0;
    for (std::size_t index = 0; index < name.size(); ++index) {
        word |=
            static_cast<std::uint64_t>(static_cast<unsigned char>(name[index]))
            << (index * 8U);
    }
    return word;
}

[[nodiscard]] std::uint8_t direction_code(std::string_view direction) {
    if (direction == "Input") {
        return kArchitectureDirectionInput;
    }
    if (direction == "Output") {
        return kArchitectureDirectionOutput;
    }
    throw DataError("invalid port direction '" + std::string(direction) + "'");
}

[[nodiscard]] std::string direction_name(std::uint8_t code) {
    if (code == kArchitectureDirectionInput) {
        return "Input";
    }
    if (code == kArchitectureDirectionOutput) {
        return "Output";
    }
    throw DataError("invalid serialized port direction");
}

}  // namespace

static_assert(sizeof(IncomingNetEdge) == 4);

std::string Architecture::instance_name(std::uint16_t x, std::uint16_t y) {
    return "SRB_" + std::to_string(x) + '_' + std::to_string(y);
}

void Architecture::populate_reverse_nets(ArchitectureLoadOptions options) {
    if (node_count() >= kInvalidNodeIndex) {
        throw DataError("architecture has too many nodes for 32-bit IDs");
    }
    if (!options.build_reverse_graph) {
        incoming_net_offsets_.clear();
        incoming_net_edges_.clear();
        return;
    }

    const std::size_t resolved_count = resolved_nets_.size();
    incoming_net_offsets_.assign(resolved_count + 1U, 0);
    for (std::size_t source = 0; source < instances_.size(); ++source) {
        for (std::size_t net_index = 0; net_index < nets_.size(); ++net_index) {
            const std::uint32_t encoded =
                resolved_nets_[source * nets_.size() + net_index];
            const InstId target = static_cast<InstId>(encoded & 0xFFFFU);
            if (target != kInvalidInstId) {
                const std::size_t slot =
                    static_cast<std::size_t>(target) * nets_.size() + net_index;
                ++incoming_net_offsets_[slot + 1U];
            }
        }
    }
    for (std::size_t index = 1; index < incoming_net_offsets_.size(); ++index) {
        incoming_net_offsets_[index] += incoming_net_offsets_[index - 1U];
    }
    incoming_net_edges_.resize(valid_net_count_);
    std::vector<std::uint32_t> net_cursor = incoming_net_offsets_;
    for (std::size_t source = 0; source < instances_.size(); ++source) {
        for (std::size_t net_index = 0; net_index < nets_.size(); ++net_index) {
            const std::uint32_t encoded =
                resolved_nets_[source * nets_.size() + net_index];
            const InstId target = static_cast<InstId>(encoded & 0xFFFFU);
            if (target == kInvalidInstId) {
                continue;
            }
            const std::size_t slot =
                static_cast<std::size_t>(target) * nets_.size() + net_index;
            incoming_net_edges_[net_cursor[slot]++] = {
                static_cast<InstId>(source),
                static_cast<EdgeDelay>(encoded >> 16U)};
        }
    }
}

void Architecture::xor_nominal_nets(
    std::span<std::uint32_t> values) const noexcept {
    std::size_t index = 0;
    for (const Instance& instance : instances_) {
        for (const NetTemplate& net : nets_) {
            const int x = instance.x + net.delta_x;
            const int y = instance.y + net.delta_y;
            std::uint32_t nominal = kInvalidResolvedNet;
            if (x >= 0 && x < kGridWidth && y >= 0 && y < kGridHeight) {
                const auto to_x = static_cast<std::uint16_t>(x);
                const auto to_y = static_cast<std::uint16_t>(y);
                nominal =
                    (line_delay_unchecked(instance.x, instance.y, to_x, to_y)
                     << 16U) |
                    coordinate_to_instance_[coordinate_index(to_x, to_y)];
            }
            values[index++] ^= nominal;
        }
    }
}

std::vector<std::uint8_t> Architecture::serialize() const {
    std::vector<std::uint8_t> payload;
    payload.reserve(resolved_nets_.size() * sizeof(std::uint32_t) +
                    (1U << 20U));
    for (const Port& port : ports_) {
        append_architecture_string16(payload, port.name);
        append_architecture_u8(payload, direction_code(port.direction));
    }
    for (const Instance& instance : instances_) {
        append_architecture_u16(payload, instance.x);
        append_architecture_u16(payload, instance.y);
    }
    append_architecture_u16_array(payload, coordinate_to_instance_);
    append_architecture_u32_array(payload, arc_offsets_);
    for (const ArcEdge& edge : arc_edges_) {
        append_architecture_u16(payload, edge.to);
        append_architecture_u16(payload, edge.delay);
    }
    append_architecture_u32_array(payload, incoming_arc_offsets_);
    for (const IncomingArcEdge& edge : incoming_arc_edges_) {
        append_architecture_u16(payload, edge.from);
        append_architecture_u16(payload, edge.delay);
    }
    for (const NetTemplate& net : nets_) {
        append_architecture_u16(payload, net.from);
        append_architecture_u16(payload, net.to);
        append_architecture_i16(payload, net.delta_x);
        append_architecture_i16(payload, net.delta_y);
    }
    append_architecture_u16_array(payload, net_index_by_port_);
    append_architecture_u32_array(payload, net_target_offsets_);
    append_architecture_u16_array(payload, net_target_indices_);
    std::vector<std::uint32_t> resolved = resolved_nets_;
    xor_nominal_nets(resolved);
    append_architecture_u32_array(payload, resolved);
    append_architecture_u32_array(payload, vertical_line_prefix_);
    append_architecture_u32_array(payload, horizontal_line_prefix_);
    if (gap_blocks_.size() > std::numeric_limits<std::uint16_t>::max()) {
        throw DataError("Gap Block count exceeds 16-bit range");
    }
    append_architecture_u16(payload,
                            static_cast<std::uint16_t>(gap_blocks_.size()));
    for (const GapBlock& block : gap_blocks_) {
        append_architecture_u16(payload, block.lower);
        append_architecture_u16(payload, block.upper);
        append_architecture_u16(payload, block.left);
        append_architecture_u16(payload, block.right);
        append_architecture_u8(payload, block.vertical_crossable ? 1 : 0);
        append_architecture_u8(payload, block.horizontal_crossable ? 1 : 0);
        append_architecture_u16(payload, block.vertical_cross_delay);
        append_architecture_u16(payload, block.horizontal_cross_delay);
    }

    if (valid_net_count_ > std::numeric_limits<std::uint32_t>::max()) {
        throw DataError("valid net count exceeds 32-bit range");
    }
    ArchitectureMetadata metadata;
    metadata.grid_width = kGridWidth;
    metadata.grid_height = kGridHeight;
    metadata.port_count = static_cast<std::uint32_t>(ports_.size());
    metadata.instance_count = static_cast<std::uint32_t>(instances_.size());
    metadata.arc_count = static_cast<std::uint32_t>(arc_edges_.size());
    metadata.net_count = static_cast<std::uint32_t>(nets_.size());
    metadata.valid_net_count = static_cast<std::uint32_t>(valid_net_count_);
    metadata.architecture_fingerprint = fingerprint();
    metadata.payload_bytes = payload.size();
    metadata.payload_checksum = architecture_checksum(payload);
    auto image = serialize_architecture_header(metadata);
    image.insert(image.end(), payload.begin(), payload.end());
    return image;
}

Architecture Architecture::load(std::span<const std::uint8_t> image,
                                ArchitectureLoadOptions options) {
    const ArchitectureMetadata metadata = parse_architecture_header(image);
    if (metadata.grid_width != kGridWidth ||
        metadata.grid_height != kGridHeight) {
        throw DataError("architecture grid size does not match the runtime");
    }
    if (metadata.payload_bytes != image.size() - kArchitectureHeaderBytes) {
        throw DataError("architecture payload size is invalid");
    }
    const std::span<const std::uint8_t> payload =
        image.subspan(kArchitectureHeaderBytes);
    if (options.verify_payload &&
        architecture_checksum(payload) != metadata.payload_checksum) {
        throw DataError("architecture payload checksum failed");
    }
    if (metadata.port_count >= kInvalidPortId ||
        metadata.instance_count >= kInvalidInstId) {
        throw DataError("architecture counts exceed identifier range");
    }

    Architecture result;
    ArchitecturePayloadReader reader(payload);
    result.ports_.reserve(metadata.port_count);
    for (std::uint32_t index = 0; index < metadata.port_count; ++index) {
        std::string name = reader.string16();
        const std::string direction = direction_name(reader.u8());
        const PortId id = static_cast<PortId>(index);
        if (!result.port_ids_.emplace(name, id).second) {
            throw DataError("duplicate port '" + name + "'");
        }
        result.ports_.push_back({id, std::move(name), direction});
    }

    const std::size_t grid_cells =
        static_cast<std::size_t>(kGridWidth) * kGridHeight;
    result.instances_.reserve(metadata.instance_count);
    result.coordinate_to_instance_.assign(grid_cells, kInvalidInstId);
    for (std::uint32_t index = 0; index < metadata.instance_count; ++index) {
        const std::uint16_t x = reader.u16();
        const std::uint16_t y = reader.u16();
        if (x >= kGridWidth || y >= kGridHeight) {
            throw DataError("serialized instance is outside the grid");
        }
        InstId& slot = result.coordinate_to_instance_[coordinate_index(x, y)];
        if (slot != kInvalidInstId) {
            throw DataError("duplicate serialized instance coordinate");
        }
        const InstId id = static_cast<InstId>(index);
        slot = id;
        result.instances_.push_back({id, instance_name(x, y), x, y});
    }
    std::vector<std::uint16_t> coordinates;
    reader.u16_array(coordinates, grid_cells);
    if (coordinates != result.coordinate_to_instance_) {
        throw DataError("serialized coordinate map does not match instances");
    }

    reader.u32_array(result.arc_offsets_,
                     static_cast<std::size_t>(metadata.port_count) + 1U);
    if (result.arc_offsets_.front() != 0 ||
        result.arc_offsets_.back() != metadata.arc_count) {
        throw DataError("serialized Arc offset table is invalid");
    }
    result.arc_edges_.reserve(metadata.arc_count);
    for (std::uint32_t index = 0; index < metadata.arc_count; ++index) {
        const PortId to = reader.u16();
        const EdgeDelay delay = reader.u16();
        if (to >= metadata.port_count) {
            throw DataError("serialized Arc target is out of range");
        }
        result.arc_edges_.push_back({to, delay});
    }
    reader.u32_array(result.incoming_arc_offsets_,
                     static_cast<std::size_t>(metadata.port_count) + 1U);
    if (result.incoming_arc_offsets_.front() != 0 ||
        result.incoming_arc_offsets_.back() != metadata.arc_count) {
        throw DataError("serialized incoming Arc offset table is invalid");
    }
    result.incoming_arc_edges_.reserve(metadata.arc_count);
    for (std::uint32_t index = 0; index < metadata.arc_count; ++index) {
        const PortId from = reader.u16();
        const EdgeDelay delay = reader.u16();
        if (from >= metadata.port_count) {
            throw DataError("serialized incoming Arc source is out of range");
        }
        result.incoming_arc_edges_.push_back({from, delay});
    }

    result.nets_.reserve(metadata.net_count);
    for (std::uint32_t index = 0; index < metadata.net_count; ++index) {
        const PortId from = reader.u16();
        const PortId to = reader.u16();
        const std::int16_t dx = reader.i16();
        const std::int16_t dy = reader.i16();
        if (from >= metadata.port_count || to >= metadata.port_count) {
            throw DataError("serialized Net port is out of range");
        }
        result.nets_.push_back({from, to, dx, dy});
    }
    reader.u16_array(result.net_index_by_port_, metadata.port_count);
    reader.u32_array(result.net_target_offsets_,
                     static_cast<std::size_t>(metadata.port_count) + 1U);
    reader.u16_array(result.net_target_indices_, metadata.net_count);
    const std::size_t resolved_count =
        static_cast<std::size_t>(metadata.instance_count) * metadata.net_count;
    reader.u32_array(result.resolved_nets_, resolved_count);
    reader.u32_array(result.vertical_line_prefix_,
                     static_cast<std::size_t>(kGridWidth) + 1U);
    reader.u32_array(result.horizontal_line_prefix_,
                     static_cast<std::size_t>(kGridHeight) + 1U);
    const std::uint16_t block_count = reader.u16();
    result.gap_blocks_.reserve(block_count);
    for (std::uint16_t index = 0; index < block_count; ++index) {
        GapBlock block;
        block.lower = reader.u16();
        block.upper = reader.u16();
        block.left = reader.u16();
        block.right = reader.u16();
        const std::uint8_t vertical = reader.u8();
        const std::uint8_t horizontal = reader.u8();
        if ((vertical > 1) || (horizontal > 1)) {
            throw DataError("serialized Gap Block crossable flag is invalid");
        }
        block.vertical_crossable = vertical != 0;
        block.horizontal_crossable = horizontal != 0;
        block.vertical_cross_delay = reader.u16();
        block.horizontal_cross_delay = reader.u16();
        result.gap_blocks_.push_back(block);
    }
    reader.expect_consumed();
    result.valid_net_count_ = metadata.valid_net_count;
    result.xor_nominal_nets(result.resolved_nets_);

    result.build_query_indexes(options.verify_payload);
    if (!options.verify_payload) {
        result.fingerprint_ = metadata.architecture_fingerprint;
    } else if (result.fingerprint() != metadata.architecture_fingerprint) {
        throw DataError(
            "architecture fingerprint differs from serialized image");
    }
    result.populate_reverse_nets(options);
    return result;
}

const Port& Architecture::port(PortId id) const {
    if (id >= ports_.size()) {
        throw std::out_of_range("port ID is outside the architecture");
    }
    return ports_[id];
}

const Instance& Architecture::instance(InstId id) const {
    if (id >= instances_.size()) {
        throw std::out_of_range("instance ID is outside the architecture");
    }
    return instances_[id];
}

void Architecture::build_query_indexes(bool fingerprint) {
    packed_coordinates_.resize(instances_.size());
    for (const Instance& instance : instances_) {
        packed_coordinates_[instance.id] =
            static_cast<std::uint32_t>(instance.x) |
            (static_cast<std::uint32_t>(instance.y) << 16U);
    }

    std::size_t capacity = 16;
    unsigned bits = 4;
    while (capacity < ports_.size() * 4U) {
        capacity *= 2U;
        ++bits;
    }
    short_port_slots_.assign(capacity, ShortPortSlot{});
    short_port_shift_ = 64U - bits;
    for (const Port& port : ports_) {
        if (port.name.empty() || port.name.size() > sizeof(std::uint64_t)) {
            continue;  // 只能走 port_ids_ 慢路径
        }
        const std::uint64_t word = pack_short_name(port.name);
        std::size_t slot = short_port_hash(word);
        while (short_port_slots_[slot].id != kInvalidPortId) {
            slot = (slot + 1U) & (capacity - 1U);
        }
        short_port_slots_[slot] = {word, port.id,
                                   static_cast<std::uint8_t>(port.name.size())};
    }
    if (fingerprint) {
        fingerprint_ = compute_fingerprint();
    }
}

PortId Architecture::find_short_port(std::string_view name) const noexcept {
    const std::uint64_t word = pack_short_name(name);
    const std::size_t mask = short_port_slots_.size() - 1U;
    for (std::size_t slot = short_port_hash(word);; slot = (slot + 1U) & mask) {
        const ShortPortSlot& entry = short_port_slots_[slot];
        if (entry.id == kInvalidPortId) {
            return kInvalidPortId;
        }
        if (entry.word == word && entry.length == name.size()) {
            return entry.id;
        }
    }
}

// 只接受规范形式 SRB_<x>_<y>/<port>（坐标 1..5 位十进制、端口名不超过
// 8 字节）；端口名在 delimiter 或 end 处结束，stop 指向结束位置。其余
// 情况返回 false，由 parse_pin_checked 给出与原实现一致的结果或错误。
bool Architecture::try_parse_pin_until(const char* begin, const char* end,
                                       char delimiter, Node& node,
                                       const char*& stop) const noexcept {
    const char* cursor = begin;
    if (short_port_slots_.empty() || end - begin < 8 ||
        std::memcmp(cursor, "SRB_", 4) != 0) {
        return false;
    }
    cursor += 4;
    const auto parse_number = [&cursor, end](char terminator,
                                             unsigned& value) noexcept {
        const char* const first = cursor;
        value = 0;
        while (cursor != end && *cursor >= '0' && *cursor <= '9') {
            if (cursor - first == 5) {
                return false;
            }
            value = value * 10U + static_cast<unsigned>(*cursor - '0');
            ++cursor;
        }
        if (cursor == first || cursor == end || *cursor != terminator) {
            return false;
        }
        ++cursor;
        return true;
    };
    unsigned x = 0;
    unsigned y = 0;
    if (!parse_number('_', x) || !parse_number('/', y) || x >= kGridWidth ||
        y >= kGridHeight) {
        return false;
    }
    const InstId inst = coordinate_to_instance_[coordinate_index(
        static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(y))];
    const char* name_end = cursor;
    while (name_end != end && *name_end != delimiter &&
           name_end - cursor <=
               static_cast<std::ptrdiff_t>(sizeof(std::uint64_t))) {
        ++name_end;
    }
    const auto length = static_cast<std::size_t>(name_end - cursor);
    if (inst == kInvalidInstId || length == 0 ||
        length > sizeof(std::uint64_t)) {
        return false;
    }
    const PortId port = find_short_port({cursor, length});
    if (port == kInvalidPortId) {
        return false;
    }
    node = {inst, port};
    stop = name_end;
    return true;
}

Node Architecture::parse_pin(std::string_view pin) const {
    Node node;
    const char* const end = pin.data() + pin.size();
    const char* stop = nullptr;
    if (try_parse_pin_until(pin.data(), end, '\0', node, stop) && stop == end) {
        return node;
    }
    return parse_pin_checked(pin);
}

Node Architecture::parse_pin_checked(std::string_view pin) const {
    const std::size_t slash = pin.find('/');
    if (slash == std::string_view::npos ||
        pin.find('/', slash + 1U) != std::string_view::npos) {
        throw DataError("invalid pin '" + std::string(pin) + "'");
    }
    const std::string_view instance_text = pin.substr(0, slash);
    const std::string_view port_text = pin.substr(slash + 1U);
    if (!instance_text.starts_with("SRB_") || port_text.empty()) {
        throw DataError("invalid pin '" + std::string(pin) + "'");
    }
    const std::string_view coordinates = instance_text.substr(4);
    const std::size_t separator = coordinates.find('_');
    if (separator == std::string_view::npos ||
        coordinates.find('_', separator + 1U) != std::string_view::npos) {
        throw DataError("invalid pin '" + std::string(pin) + "'");
    }
    const std::uint16_t x =
        parse_coordinate(coordinates.substr(0, separator), pin);
    const std::uint16_t y =
        parse_coordinate(coordinates.substr(separator + 1U), pin);
    if (x >= kGridWidth || y >= kGridHeight) {
        throw DataError("pin coordinate is outside the grid: '" +
                        std::string(pin) + "'");
    }
    const InstId inst = coordinate_to_instance_[coordinate_index(x, y)];
    if (inst == kInvalidInstId) {
        throw DataError("pin refers to a Gap Block: '" + std::string(pin) +
                        "'");
    }
    const auto port_iterator = port_ids_.find(port_text);
    if (port_iterator == port_ids_.end()) {
        throw DataError("unknown port in pin '" + std::string(pin) + "'");
    }
    return {inst, port_iterator->second};
}

std::string Architecture::format_pin(Node node) const {
    return instance(node.inst).name + '/' + port(node.port).name;
}

NodeIndex Architecture::encode(Node node) const {
    if (node.inst >= instances_.size() || node.port >= ports_.size()) {
        throw std::out_of_range("node is outside the architecture");
    }
    return static_cast<NodeIndex>(
        static_cast<std::size_t>(node.inst) * ports_.size() + node.port);
}

Node Architecture::decode(NodeIndex index) const {
    if (index >= node_count()) {
        throw std::out_of_range("node index is outside the architecture");
    }
    return {static_cast<InstId>(index / ports_.size()),
            static_cast<PortId>(index % ports_.size())};
}

std::span<const ArcEdge> Architecture::outgoing_arcs(PortId port_id) const {
    if (port_id >= ports_.size()) {
        throw std::out_of_range("port ID is outside the architecture");
    }
    const std::uint32_t begin = arc_offsets_[port_id];
    const std::uint32_t end = arc_offsets_[port_id + 1U];
    return {arc_edges_.data() + begin, end - begin};
}

std::span<const IncomingArcEdge> Architecture::incoming_arcs(
    PortId port_id) const {
    if (port_id >= ports_.size()) {
        throw std::out_of_range("port ID is outside the architecture");
    }
    const std::uint32_t begin = incoming_arc_offsets_[port_id];
    const std::uint32_t end = incoming_arc_offsets_[port_id + 1U];
    return {incoming_arc_edges_.data() + begin, end - begin};
}

std::optional<GraphEdge> Architecture::outgoing_net(Node node) const {
    GraphEdge edge;
    if (!resolved_net(node, edge)) {
        return std::nullopt;
    }
    return edge;
}

std::optional<std::uint16_t> Architecture::net_index(PortId source_port) const {
    if (source_port >= ports_.size()) {
        throw std::out_of_range("port ID is outside the architecture");
    }
    const std::uint16_t index = net_index_by_port_[source_port];
    if (index == std::numeric_limits<std::uint16_t>::max()) {
        return std::nullopt;
    }
    return index;
}

TotalDelay Architecture::line_delay(Node from, Node to) const {
    return line_delay(x_of(from.inst), y_of(from.inst), x_of(to.inst),
                      y_of(to.inst));
}

TotalDelay Architecture::line_delay(std::uint16_t from_x, std::uint16_t from_y,
                                    std::uint16_t to_x,
                                    std::uint16_t to_y) const {
    if (from_x >= kGridWidth || to_x >= kGridWidth || from_y >= kGridHeight ||
        to_y >= kGridHeight) {
        throw std::out_of_range("line-delay coordinate is outside the grid");
    }
    return line_delay_unchecked(from_x, from_y, to_x, to_y);
}

std::uint64_t Architecture::compute_fingerprint() const noexcept {
    // Stable FNV-1a over the parsed graph rather than JSON bytes. Equivalent
    // architecture files with different whitespace therefore remain usable.
    std::uint64_t hash = 1469598103934665603ULL;
    const auto mix = [&hash](std::uint64_t value) {
        for (unsigned byte = 0; byte < 8U; ++byte) {
            hash ^= (value >> (byte * 8U)) & 0xFFU;
            hash *= 1099511628211ULL;
        }
    };
    mix(kGridWidth);
    mix(kGridHeight);
    mix(ports_.size());
    for (const Port& value : ports_) {
        for (const char character : value.name) {
            hash ^= static_cast<unsigned char>(character);
            hash *= 1099511628211ULL;
        }
        mix(value.direction == "Input" ? 1U : 2U);
    }
    mix(instances_.size());
    for (const Instance& value : instances_) {
        mix(value.x);
        mix(value.y);
    }
    mix(arc_edges_.size());
    for (PortId from = 0; from < ports_.size(); ++from) {
        for (const ArcEdge& edge : outgoing_arcs(from)) {
            mix(from);
            mix(edge.to);
            mix(edge.delay);
        }
    }
    mix(nets_.size());
    for (const NetTemplate& net : nets_) {
        mix(net.from);
        mix(net.to);
        mix(static_cast<std::uint16_t>(net.delta_x));
        mix(static_cast<std::uint16_t>(net.delta_y));
    }
    mix(resolved_nets_.size());
    for (const std::uint32_t net : resolved_nets_) {
        mix(net);
    }
    mix(gap_blocks_.size());
    for (const GapBlock& block : gap_blocks_) {
        mix(block.lower);
        mix(block.upper);
        mix(block.left);
        mix(block.right);
        mix(block.vertical_crossable ? 1U : 0U);
        mix(block.horizontal_crossable ? 1U : 0U);
        mix(block.vertical_cross_delay);
        mix(block.horizontal_cross_delay);
    }
    return hash;
}

std::optional<EdgeDelay> Architecture::edge_delay(Node from, Node to) const {
    std::optional<EdgeDelay> result;
    for_each_out_edge(from, [&](const GraphEdge& edge) {
        if (edge.to == to && (!result || edge.delay < *result)) {
            result = edge.delay;
        }
    });
    return result;
}

}  // namespace vtr_exact
