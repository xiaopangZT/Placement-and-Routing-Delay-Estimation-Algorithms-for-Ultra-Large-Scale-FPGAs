#include "vtr_exact/lookahead_builder.hpp"

// 从架构图 + 校准 CSV 生成 lookahead 图像：局部 Arc、wire 图、残差表。

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <queue>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "vtr_exact/calibration.hpp"
#include "vtr_exact/csv.hpp"
#include "vtr_exact/lookahead.hpp"
#include "vtr_exact/lookahead_format.hpp"

namespace {

using vtr_exact::Architecture;
using vtr_exact::EdgeDelay;
using vtr_exact::PortId;

constexpr std::int32_t kDxMin =
    -static_cast<std::int32_t>(Architecture::kGridWidth) + 1;
constexpr std::int32_t kDxMax =
    static_cast<std::int32_t>(Architecture::kGridWidth) - 1;
constexpr std::int32_t kDyMin =
    -static_cast<std::int32_t>(Architecture::kGridHeight) + 1;
constexpr std::int32_t kDyMax =
    static_cast<std::int32_t>(Architecture::kGridHeight) - 1;
constexpr std::uint32_t kMapWidth =
    static_cast<std::uint32_t>(kDxMax - kDxMin + 1);
constexpr std::uint32_t kMapHeight =
    static_cast<std::uint32_t>(kDyMax - kDyMin + 1);
constexpr std::uint32_t kMapPlane = kMapWidth * kMapHeight;
constexpr std::uint32_t kInfinity = vtr_exact::kMissingLookahead;

struct Variant {
    std::int16_t dx{};
    std::int16_t dy{};
    EdgeDelay delay{};
};

struct ReverseTransition {
    std::uint16_t predecessor_wire{};
    std::int16_t dx{};
    std::int16_t dy{};
    std::uint16_t cost{};
};

struct BucketEntry {
    std::uint32_t distance{};
    std::uint32_t state{};
};

[[nodiscard]] std::vector<std::vector<Variant>> collect_variants(
    const Architecture& architecture) {
    std::vector<std::vector<Variant>> result(architecture.net_count());
    const auto nets = architecture.nets();
    for (const auto& instance : architecture.instances()) {
        for (std::size_t wire = 0; wire < nets.size(); ++wire) {
            const auto edge =
                architecture.outgoing_net({instance.id, nets[wire].from});
            if (!edge) {
                continue;
            }
            const auto& target = architecture.instance(edge->to.inst);
            const auto dx = static_cast<std::int16_t>(
                static_cast<int>(target.x) - static_cast<int>(instance.x));
            const auto dy = static_cast<std::int16_t>(
                static_cast<int>(target.y) - static_cast<int>(instance.y));
            const vtr_exact::TotalDelay line_delay = architecture.line_delay(
                instance.x, instance.y, target.x, target.y);
            if (line_delay > edge->delay) {
                throw vtr_exact::DataError(
                    "resolved Net delay is smaller than its Line delay");
            }
            const auto profile_delay = static_cast<EdgeDelay>(
                static_cast<vtr_exact::TotalDelay>(edge->delay) - line_delay);
            auto& variants = result[wire];
            const auto found = std::find_if(variants.begin(), variants.end(),
                                            [dx, dy](const Variant& v) {
                                                return v.dx == dx && v.dy == dy;
                                            });
            if (found == variants.end()) {
                variants.push_back({dx, dy, profile_delay});
            } else if (profile_delay < found->delay) {
                found->delay = profile_delay;
            }
        }
    }
    return result;
}

[[nodiscard]] std::uint32_t state_index(std::uint16_t wire, std::int32_t dx,
                                        std::int32_t dy) {
    const auto x = static_cast<std::uint32_t>(dx - kDxMin);
    const auto y = static_cast<std::uint32_t>(dy - kDyMin);
    return static_cast<std::uint32_t>(wire) * kMapPlane + y * kMapWidth + x;
}

[[nodiscard]] std::vector<std::uint16_t> build_wire_map(
    const Architecture& architecture,
    const std::vector<std::vector<Variant>>& variants, bool verbose) {
    const std::size_t wire_count = architecture.net_count();
    std::vector<std::vector<ReverseTransition>> incoming(wire_count);
    std::uint32_t maximum_edge = 0;
    const auto nets = architecture.nets();
    for (std::size_t predecessor = 0; predecessor < wire_count; ++predecessor) {
        const PortId arrival = nets[predecessor].to;
        std::vector<std::uint16_t> switch_cost(wire_count,
                                               vtr_exact::kMissingLookahead);
        for (const auto& arc : architecture.outgoing_arcs(arrival)) {
            const auto successor = architecture.net_index(arc.to);
            if (successor && arc.delay < switch_cost[*successor]) {
                switch_cost[*successor] = arc.delay;
            }
        }
        for (std::size_t successor = 0; successor < wire_count; ++successor) {
            if (switch_cost[successor] == vtr_exact::kMissingLookahead) {
                continue;
            }
            for (const Variant& variant : variants[predecessor]) {
                const std::uint32_t cost =
                    static_cast<std::uint32_t>(variant.delay) +
                    switch_cost[successor];
                if (cost >= kInfinity) {
                    continue;
                }
                incoming[successor].push_back(
                    {static_cast<std::uint16_t>(predecessor), variant.dx,
                     variant.dy, static_cast<std::uint16_t>(cost)});
                maximum_edge = std::max(maximum_edge, cost);
            }
        }
    }
    maximum_edge = std::max<std::uint32_t>(maximum_edge, 1U);

    const std::size_t state_count = wire_count * kMapPlane;
    std::vector<std::uint16_t> distance(state_count,
                                        vtr_exact::kMissingLookahead);
    std::vector<std::uint8_t> finalized(state_count, 0);
    std::vector<std::vector<BucketEntry>> buckets(maximum_edge + 1U);
    std::size_t pending = 0;
    std::uint32_t current = kInfinity;
    auto push = [&](std::uint32_t state, std::uint32_t value) {
        if (value >= kInfinity || value >= distance[state]) {
            return;
        }
        distance[state] = static_cast<std::uint16_t>(value);
        buckets[value % buckets.size()].push_back({value, state});
        ++pending;
        current = std::min(current, value);
    };

    for (std::size_t wire = 0; wire < wire_count; ++wire) {
        for (const Variant& variant : variants[wire]) {
            push(state_index(static_cast<std::uint16_t>(wire), variant.dx,
                             variant.dy),
                 variant.delay);
        }
    }

    std::size_t settled = 0;
    std::uint32_t last_report = 0;
    while (pending != 0 && current < kInfinity) {
        auto& bucket = buckets[current % buckets.size()];
        if (bucket.empty()) {
            ++current;
            continue;
        }
        const BucketEntry entry = bucket.back();
        bucket.pop_back();
        --pending;
        if (entry.distance != current ||
            distance[entry.state] != entry.distance ||
            finalized[entry.state] != 0) {
            continue;
        }
        finalized[entry.state] = 1;
        ++settled;
        const std::uint16_t successor =
            static_cast<std::uint16_t>(entry.state / kMapPlane);
        const std::uint32_t coordinate = entry.state % kMapPlane;
        const std::int32_t dx =
            static_cast<std::int32_t>(coordinate % kMapWidth) + kDxMin;
        const std::int32_t dy =
            static_cast<std::int32_t>(coordinate / kMapWidth) + kDyMin;
        for (const ReverseTransition& edge : incoming[successor]) {
            const std::int32_t predecessor_dx = dx + edge.dx;
            const std::int32_t predecessor_dy = dy + edge.dy;
            if (predecessor_dx < kDxMin || predecessor_dx > kDxMax ||
                predecessor_dy < kDyMin || predecessor_dy > kDyMax) {
                continue;
            }
            const std::uint32_t candidate = entry.distance + edge.cost;
            push(state_index(edge.predecessor_wire, predecessor_dx,
                             predecessor_dy),
                 candidate);
        }
        if (verbose) {
            const std::uint32_t percent = static_cast<std::uint32_t>(
                (settled * 100U) / std::max<std::size_t>(state_count, 1U));
            if (percent >= last_report + 10U) {
                last_report = percent;
                std::cerr << "lookahead profiling: " << percent
                          << "% settled\n";
            }
        }
    }
    if (verbose) {
        std::cerr << "lookahead profiling: settled " << settled << " / "
                  << state_count << " states\n";
    }
    return distance;
}

void append_u16_vector(std::vector<std::uint8_t>& output,
                       const std::vector<std::uint16_t>& values) {
    output.reserve(output.size() + values.size() * sizeof(std::uint16_t));
    for (const std::uint16_t value : values) {
        vtr_exact::append_u16(output, value);
    }
}

void append_i16_vector(std::vector<std::uint8_t>& output,
                       const std::vector<std::int16_t>& values) {
    output.reserve(output.size() + values.size() * sizeof(std::int16_t));
    for (const std::int16_t value : values) {
        std::uint16_t encoded{};
        static_assert(sizeof(encoded) == sizeof(value));
        std::memcpy(&encoded, &value, sizeof(encoded));
        vtr_exact::append_u16(output, encoded);
    }
}

[[nodiscard]] std::uint16_t encode_location_code(
    int x, int y, std::span<const vtr_exact::GapBlock> blocks) {
    const int edge =
        std::min({x, y, static_cast<int>(Architecture::kGridWidth) - 1 - x,
                  static_cast<int>(Architecture::kGridHeight) - 1 - y});
    std::uint16_t best_block = vtr_exact::kLocationNoBlock;
    int best_dist = 32;
    std::uint16_t best_side = vtr_exact::kLocationSideNone;
    for (std::size_t index = 0; index < blocks.size(); ++index) {
        const auto& block = blocks[index];
        int distance_x = 0;
        int distance_y = 0;
        std::uint16_t side = vtr_exact::kLocationSideNone;
        if (x < block.left) {
            distance_x = static_cast<int>(block.left) - x;
            side = vtr_exact::kLocationSideWest;
        } else if (x > block.right) {
            distance_x = x - static_cast<int>(block.right);
            side = vtr_exact::kLocationSideEast;
        }
        if (y < block.lower) {
            distance_y = static_cast<int>(block.lower) - y;
            if (distance_y >= distance_x) {
                side = vtr_exact::kLocationSideSouth;
            }
        } else if (y > block.upper) {
            distance_y = y - static_cast<int>(block.upper);
            if (distance_y >= distance_x) {
                side = vtr_exact::kLocationSideNorth;
            }
        }
        const int distance = std::max(distance_x, distance_y);
        if (best_block == vtr_exact::kLocationNoBlock || distance < best_dist ||
            (distance == best_dist && index < best_block)) {
            best_dist = distance;
            best_block = static_cast<std::uint16_t>(index);
            best_side = side;
        }
    }
    if (best_block == vtr_exact::kLocationNoBlock || best_dist >= 32) {
        return vtr_exact::pack_location_code(
            static_cast<std::uint16_t>(vtr_exact::proximity_bucket(edge)), 4,
            vtr_exact::kLocationSideNone, vtr_exact::kLocationNoBlock);
    }
    return vtr_exact::pack_location_code(
        static_cast<std::uint16_t>(vtr_exact::proximity_bucket(edge)),
        static_cast<std::uint16_t>(vtr_exact::proximity_bucket(best_dist)),
        best_side, best_block);
}

// ti_fallback：TI 表覆盖全部候选端口时，剖面模型只剩回退用途（没有 TI
// 表的端口、TI 不可达的行），去掉短程表与距离校准表（约 80 MB 原始、
// 4.9 MB 压缩），其余校准照常拟合。
[[nodiscard]] std::vector<std::uint8_t> build_lookahead_image_from_readers(
    const Architecture& architecture,
    std::span<vtr_exact::QueryCsvReader* const> answer_readers, bool verbose,
    bool ti_fallback) {
    if (architecture.net_count() != 160U) {
        throw vtr_exact::DataError(
            "lookahead format expects exactly 160 Net wire types");
    }
    if (verbose) {
        std::cerr << "lookahead: collecting resolved Net variants\n";
    }
    const auto variants = collect_variants(architecture);
    const auto local = vtr_exact::local_arc_distances(architecture);
    const auto wire_map = build_wire_map(architecture, variants, verbose);

    const std::size_t ports = architecture.port_count();
    const std::size_t wires = architecture.net_count();
    std::vector<std::uint16_t> wire_ports;
    wire_ports.reserve(wires);
    for (const auto& net : architecture.nets()) {
        wire_ports.push_back(net.from);
    }
    std::vector<std::uint16_t> source_to_wire(ports * wires);
    for (std::size_t port = 0; port < ports; ++port) {
        for (std::size_t wire = 0; wire < wires; ++wire) {
            source_to_wire[port * wires + wire] =
                local[port * ports + wire_ports[wire]];
        }
    }
    std::vector<std::uint16_t> target_cost(ports, vtr_exact::kMissingLookahead);
    for (std::size_t port = 0; port < ports; ++port) {
        for (const auto& net : architecture.nets()) {
            target_cost[port] = std::min(
                target_cost[port],
                local[static_cast<std::size_t>(net.to) * ports + port]);
        }
    }

    std::vector<std::uint16_t> target_class(ports,
                                            vtr_exact::kMissingLookahead);
    std::map<std::vector<std::uint16_t>, std::uint16_t> class_ids;
    std::vector<std::vector<std::uint16_t>> class_access;
    for (std::size_t port = 0; port < ports; ++port) {
        std::vector<std::uint16_t> access(wires);
        bool any = false;
        for (std::size_t wire = 0; wire < wires; ++wire) {
            access[wire] =
                local[static_cast<std::size_t>(architecture.nets()[wire].to) *
                          ports +
                      port];
            if (access[wire] != vtr_exact::kMissingLookahead) {
                any = true;
            }
        }
        if (!any) {
            continue;
        }
        const auto [iterator, inserted] = class_ids.emplace(
            access, static_cast<std::uint16_t>(class_ids.size()));
        if (inserted) {
            class_access.push_back(iterator->first);
        }
        target_class[port] = iterator->second;
    }
    if (class_ids.size() > std::numeric_limits<std::uint16_t>::max()) {
        throw vtr_exact::DataError("too many target access classes");
    }
    if (ti_fallback) {
        // 没有短程表：全部目标端口无类别，剖面模型近处也查源端口平面。
        std::fill(target_class.begin(), target_class.end(),
                  vtr_exact::kMissingLookahead);
        class_access.clear();
    }
    const std::size_t class_count = class_access.size();
    if (verbose) {
        std::cerr << "lookahead: " << class_count << " target access classes\n";
    }
    std::vector<std::uint16_t> short_map(
        class_count * vtr_exact::kShortLookaheadPlane * wires,
        vtr_exact::kMissingLookahead);
    for (std::size_t klass = 0; klass < class_count; ++klass) {
        for (int dy = -vtr_exact::kShortLookaheadRadius;
             dy <= vtr_exact::kShortLookaheadRadius; ++dy) {
            for (int dx = -vtr_exact::kShortLookaheadRadius;
                 dx <= vtr_exact::kShortLookaheadRadius; ++dx) {
                const std::size_t coordinate =
                    static_cast<std::size_t>(dy - kDyMin) * kMapWidth +
                    static_cast<std::size_t>(dx - kDxMin);
                const std::size_t short_coordinate =
                    vtr_exact::short_lookahead_coordinate(dx, dy);
                const std::size_t column =
                    (klass * vtr_exact::kShortLookaheadPlane +
                     short_coordinate) *
                    wires;
                for (std::size_t wire = 0; wire < wires; ++wire) {
                    const std::uint16_t body =
                        wire_map[wire * kMapPlane + coordinate];
                    const std::uint16_t tail = class_access[klass][wire];
                    if (body == vtr_exact::kMissingLookahead ||
                        tail == vtr_exact::kMissingLookahead) {
                        continue;
                    }
                    const std::uint32_t sum =
                        static_cast<std::uint32_t>(body) + tail;
                    if (sum >= kInfinity) {
                        continue;
                    }
                    short_map[column + wire] = static_cast<std::uint16_t>(sum);
                }
            }
        }
    }

    std::vector<std::uint16_t> reachable_offsets(ports + 1U, 0);
    std::vector<std::uint16_t> reachable_entries;
    reachable_entries.reserve(ports * 8U);
    for (std::size_t port = 0; port < ports; ++port) {
        if (reachable_entries.size() / 2U >
            std::numeric_limits<std::uint16_t>::max()) {
            throw vtr_exact::DataError("reachable wire list exceeds uint16");
        }
        reachable_offsets[port] =
            static_cast<std::uint16_t>(reachable_entries.size() / 2U);
        for (std::size_t wire = 0; wire < wires; ++wire) {
            const std::uint16_t cost = source_to_wire[port * wires + wire];
            if (cost == vtr_exact::kMissingLookahead) {
                continue;
            }
            reachable_entries.push_back(static_cast<std::uint16_t>(wire));
            reachable_entries.push_back(cost);
        }
    }
    reachable_offsets.back() =
        static_cast<std::uint16_t>(reachable_entries.size() / 2U);

    std::vector<std::uint16_t> location_codes(architecture.instance_count());
    for (const auto& instance : architecture.instances()) {
        location_codes[instance.id] = encode_location_code(
            instance.x, instance.y, architecture.gap_blocks());
    }
    std::vector<std::uint16_t> block_flags(architecture.gap_blocks().size());
    for (std::size_t index = 0; index < architecture.gap_blocks().size();
         ++index) {
        const auto& block = architecture.gap_blocks()[index];
        std::uint16_t flags = 0;
        if (block.horizontal_crossable) {
            flags |= vtr_exact::kBlockFlagHorizontal;
        }
        if (block.vertical_crossable) {
            flags |= vtr_exact::kBlockFlagVertical;
        }
        block_flags[index] = flags;
    }
    if (block_flags.size() > vtr_exact::kLocationNoBlock) {
        throw vtr_exact::DataError("too many Gap Blocks for location encoding");
    }

    // v6：位移表逐 wire 平面做行差分后再写入（运行期按需解码）。
    std::vector<std::uint16_t> encoded_map = wire_map;
    for (std::size_t wire = 0; wire < wires; ++wire) {
        vtr_exact::encode_plane_rows(std::span<std::uint16_t>(encoded_map)
                                         .subspan(wire * kMapPlane, kMapPlane),
                                     kMapWidth, kMapHeight,
                                     static_cast<std::size_t>(-kDyMin),
                                     vtr_exact::kPlaneRowLag);
    }

    auto calibration = vtr_exact::fit_legacy_calibration({}, ports);
    std::vector<std::uint8_t> payload;
    append_u16_vector(payload, wire_ports);
    append_u16_vector(payload, source_to_wire);
    append_u16_vector(payload, target_cost);
    append_u16_vector(payload, local);
    append_u16_vector(payload, encoded_map);  // [wire][coord]，行差分
    append_u16_vector(payload, target_class);
    append_u16_vector(payload, short_map);
    append_u16_vector(payload, reachable_offsets);
    append_u16_vector(payload, reachable_entries);
    append_u16_vector(payload, location_codes);
    vtr_exact::append_u16(payload,
                          static_cast<std::uint16_t>(block_flags.size()));
    append_u16_vector(payload, block_flags);
    append_i16_vector(payload, calibration.pair);
    append_i16_vector(payload, calibration.direction);
    append_i16_vector(payload, vtr_exact::distance_table_in_image_order(
                                   calibration.distance));
    append_i16_vector(payload, calibration.location);
    append_i16_vector(payload, calibration.obstacle);
    append_i16_vector(payload, calibration.shape);
    append_i16_vector(payload, calibration.shape_mod);

    vtr_exact::LookaheadMetadata metadata;
    metadata.grid_width = Architecture::kGridWidth;
    metadata.grid_height = Architecture::kGridHeight;
    metadata.port_count = static_cast<std::uint32_t>(ports);
    metadata.wire_count = static_cast<std::uint32_t>(wires);
    metadata.dx_min = kDxMin;
    metadata.dx_max = kDxMax;
    metadata.dy_min = kDyMin;
    metadata.dy_max = kDyMax;
    metadata.architecture_fingerprint = architecture.fingerprint();
    metadata.payload_bytes = payload.size();
    metadata.payload_checksum = vtr_exact::lookahead_checksum(payload);
    metadata.short_class_count = static_cast<std::uint32_t>(class_count);
    metadata.instance_count =
        static_cast<std::uint32_t>(architecture.instance_count());
    auto image = vtr_exact::serialize_lookahead_header(metadata);
    image.insert(image.end(), payload.begin(), payload.end());

    if (verbose) {
        std::cerr << "lookahead: calibrating final O(1) estimator\n";
    }
    // 校准样本：公开答案 + 可选的离线精确标签（同为 From,To,delay）。
    const vtr_exact::MapLookahead lookahead(image, architecture);
    const auto classes = vtr_exact::calibration_classes(architecture);
    std::vector<vtr_exact::CalibrationSample> samples;
    vtr_exact::QueryRecord record;
    for (vtr_exact::QueryCsvReader* answers : answer_readers) {
        if (answers->kind() != vtr_exact::CsvKind::kAnswer) {
            throw vtr_exact::DataError(std::string(answers->origin()) +
                                       ": calibration requires From,To,delay");
        }
        const std::size_t before = samples.size();
        while (answers->next(record)) {
            if (!record.expected_delay) {
                throw vtr_exact::DataError("calibration row has no delay");
            }
            if (record.from == record.to ||
                (record.from.inst == record.to.inst &&
                 local[static_cast<std::size_t>(record.from.port) * ports +
                       record.to.port] != vtr_exact::kMissingLookahead)) {
                continue;
            }
            samples.push_back(vtr_exact::calibration_sample(
                architecture, classes, record.from, record.to,
                lookahead.estimate_base(architecture, record.from, record.to),
                *record.expected_delay, lookahead.location_codes(),
                lookahead.block_flags()));
        }
        if (verbose) {
            std::cerr << "lookahead: " << samples.size() - before
                      << " calibration samples from " << answers->origin()
                      << '\n';
        }
    }
    calibration = vtr_exact::fit_calibration(samples, classes);
    if (ti_fallback) {
        // 距离校准只对候选端口对有条目，而它们都走 TI 表。
        std::fill(calibration.distance.begin(), calibration.distance.end(),
                  vtr_exact::kMissingCalibration);
    }
    vtr_exact::replace_calibration(image, calibration);
    if (verbose) {
        std::cerr << "lookahead: built " << image.size()
                  << " bytes, fingerprint=0x" << std::hex
                  << metadata.architecture_fingerprint << std::dec << '\n';
    }
    return image;
}

}  // namespace

namespace vtr_exact {

std::vector<std::uint16_t> local_arc_distances(
    const Architecture& architecture) {
    const std::size_t count = architecture.port_count();
    std::vector<std::uint16_t> result(count * count, kMissingLookahead);
    using Entry = std::pair<std::uint32_t, PortId>;
    for (PortId source = 0; source < count; ++source) {
        std::vector<std::uint32_t> distance(
            count, std::numeric_limits<std::uint32_t>::max());
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>>
            queue;
        distance[source] = 0;
        queue.emplace(0, source);
        while (!queue.empty()) {
            const auto [cost, port] = queue.top();
            queue.pop();
            if (cost != distance[port]) {
                continue;
            }
            for (const auto& arc : architecture.outgoing_arcs(port)) {
                const std::uint32_t candidate = cost + arc.delay;
                if (candidate < distance[arc.to] && candidate < kInfinity) {
                    distance[arc.to] = candidate;
                    queue.emplace(candidate, arc.to);
                }
            }
        }
        for (std::size_t target = 0; target < count; ++target) {
            if (distance[target] < kInfinity) {
                result[static_cast<std::size_t>(source) * count + target] =
                    static_cast<std::uint16_t>(distance[target]);
            }
        }
    }
    return result;
}

std::vector<std::uint8_t> build_lookahead_image(
    const Architecture& architecture, const std::filesystem::path& answer_csv,
    bool verbose) {
    return build_lookahead_image(
        architecture, std::span<const std::filesystem::path>(&answer_csv, 1),
        verbose);
}

std::vector<std::uint8_t> build_lookahead_image(
    const Architecture& architecture,
    std::span<const std::filesystem::path> answer_csvs, bool verbose,
    bool ti_fallback) {
    if (answer_csvs.empty()) {
        throw DataError("calibration requires at least one answer CSV");
    }
    std::vector<std::unique_ptr<QueryCsvReader>> readers;
    std::vector<QueryCsvReader*> pointers;
    for (const std::filesystem::path& path : answer_csvs) {
        readers.push_back(std::make_unique<QueryCsvReader>(path, architecture));
        pointers.push_back(readers.back().get());
    }
    return build_lookahead_image_from_readers(architecture, pointers, verbose,
                                              ti_fallback);
}

std::vector<std::uint8_t> build_lookahead_image(
    const Architecture& architecture, std::span<const std::uint8_t> answer_csv,
    bool verbose) {
    const std::string_view text(
        reinterpret_cast<const char*>(answer_csv.data()), answer_csv.size());
    QueryCsvReader reader(text, architecture, "delay_estimate_ans.csv");
    QueryCsvReader* const pointer = &reader;
    return build_lookahead_image_from_readers(
        architecture, std::span<QueryCsvReader* const>(&pointer, 1), verbose,
        false);
}

}  // namespace vtr_exact
