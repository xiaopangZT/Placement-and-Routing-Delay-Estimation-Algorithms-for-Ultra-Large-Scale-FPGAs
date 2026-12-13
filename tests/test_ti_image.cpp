// 离线 TI 镜像工具库（ti_image.hpp）与格式 v4 共用编码（ti_format.hpp）的
// 聚焦测试，用小网格的合成镜像，不依赖生成的表：头的往返与带分界的单元码、
// 头与校验和校验（含非法带分界）、From 端口
// 与表描述的校验（越界、嵌套基表、属主不用自己的表）、平面字节拆分与残差
// 的还原、偏移单元差分往返与残差还原、lane 轮换、借用来源改写（校验和
// 重算、非法改写回滚）、残差计算与字节拆分、偏移的无损规范化（目标 To
// 端口的 W 模型代价不变、只调大、其余端口的到达代价清空）。用法：
// test_ti_image <tmp-dir>

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/ti_format.hpp"
#include "vtr_exact/ti_image.hpp"

namespace {

using namespace vtr_exact;

int failures = 0;

void check(bool condition, std::string_view what) {
    if (!condition) {
        std::cerr << "FAILED: " << what << '\n';
        ++failures;
    }
}

template <typename Function>
std::string error_of(Function&& function) {
    try {
        function();
    } catch (const std::exception& error) {
        return error.what();
    }
    return {};
}

void store_u16(std::vector<std::uint8_t>& payload, std::size_t offset,
               std::uint16_t value) {
    payload[offset] = static_cast<std::uint8_t>(value & 0xFFU);
    payload[offset + 1U] = static_cast<std::uint8_t>(value >> 8U);
}

// 12 x 14 网格、4 条线、2 个距离段、x 一个带分界、y 两个带分界的合成
// 镜像（bands 为假时不分带）；载荷内容随机，只有小段
// （From 端口、表描述、线槽位、距离段）按参数写入。arrivals 不为空时
// （[port][slot]）覆盖随机的到达代价。
std::vector<std::uint8_t> make_image(
    std::span<const TiSource> sources, std::span<const TiTable> planes,
    std::span<const TiTable> offsets, std::uint64_t fingerprint, unsigned seed,
    std::span<const std::uint16_t> arrivals = {}, bool bands = true) {
    TiMetadata metadata;
    metadata.grid_width = 12;
    metadata.grid_height = 14;
    metadata.port_count = 6;
    metadata.wire_count = 4;
    metadata.plane_count = static_cast<std::uint32_t>(planes.size());
    metadata.offset_count = static_cast<std::uint32_t>(offsets.size());
    metadata.source_count = static_cast<std::uint32_t>(sources.size());
    metadata.group_count = kTiGroupCount;
    metadata.lane_slots = kTiLaneSlots;
    metadata.near_radius = static_cast<std::uint32_t>(kTiNearRadius);
    metadata.exact_x = 3;
    metadata.modulo_x = 2;
    metadata.exact_y = 3;
    metadata.modulo_y = 2;
    if (bands) {
        metadata.x_band_count = 1;
        metadata.x_bands = {7};
        metadata.y_band_count = 2;
        metadata.y_bands = {6, 10};
    }
    metadata.distance_bins = 2;
    metadata.block_count = 0;
    metadata.architecture_fingerprint = fingerprint;
    std::vector<std::uint16_t> bins(ti_distance_span(metadata));
    for (std::size_t distance = 0; distance < bins.size(); ++distance) {
        bins[distance] = distance >= 9U ? 1U : 0U;
    }
    const std::vector<std::uint16_t> cells = ti_cell_map(metadata, bins);
    metadata.cell_count = static_cast<std::uint32_t>(
        std::count_if(cells.begin(), cells.end(),
                      [](std::uint16_t cell) { return cell != kTiNoCell; }));
    const TiLayout layout = ti_layout(metadata);
    std::vector<std::uint8_t> payload(layout.total);
    std::mt19937 random(seed);
    for (std::size_t index = layout.arrivals; index < layout.total; ++index) {
        payload[index] = static_cast<std::uint8_t>(random());
    }
    for (std::size_t index = 0; index < sources.size(); ++index) {
        const std::size_t base = layout.sources + index * kTiSourceFields * 2U;
        const TiSource& source = sources[index];
        store_u16(payload, base, source.port);
        store_u16(payload, base + 2U, source.plane);
        store_u16(payload, base + 4U, source.plane_rotation);
        store_u16(payload, base + 6U, source.offset);
        store_u16(payload, base + 8U, source.offset_rotation);
    }
    const auto store_tables = [&](std::size_t offset,
                                  std::span<const TiTable> tables) {
        for (std::size_t index = 0; index < tables.size(); ++index) {
            const std::size_t base = offset + index * kTiTableFields * 2U;
            store_u16(payload, base, tables[index].owner);
            store_u16(payload, base + 2U, tables[index].base);
            store_u16(payload, base + 4U, tables[index].rotation);
        }
    };
    store_tables(layout.plane_tables, planes);
    store_tables(layout.offset_tables, offsets);
    for (std::size_t wire = 0; wire < metadata.wire_count; ++wire) {
        // lane 0..3 各一条线（槽位 lane * 24）。
        store_u16(payload, layout.wire_slot + wire * 2U,
                  static_cast<std::uint16_t>(wire * kTiLaneSlots));
    }
    for (std::size_t index = 0; index < bins.size(); ++index) {
        store_u16(payload, layout.distance_bin + index * 2U, bins[index]);
    }
    for (std::size_t index = 0; index < arrivals.size(); ++index) {
        store_u16(payload, layout.arrivals + index * 2U, arrivals[index]);
    }
    metadata.payload_bytes = payload.size();
    metadata.payload_checksum = lookahead_checksum(payload);
    std::vector<std::uint8_t> image = serialize_ti_header(metadata);
    image.insert(image.end(), payload.begin(), payload.end());
    return image;
}

// 端口 1、2、4 自有，端口 2 的平面与偏移是对端口 1 的残差（轮换 3 / 0），
// 端口 3 是混合（自己的平面、借用端口 4 的偏移，轮换 5），端口 5 是别名
// （借用端口 1 的平面与偏移，轮换 2）。
const TiSource kSources[] = {
    {.port = 1,
     .plane = 0,
     .plane_rotation = 0,
     .offset = 0,
     .offset_rotation = 0},
    {.port = 2,
     .plane = 1,
     .plane_rotation = 0,
     .offset = 1,
     .offset_rotation = 0},
    {.port = 3,
     .plane = 2,
     .plane_rotation = 0,
     .offset = 2,
     .offset_rotation = 5},
    {.port = 4,
     .plane = 3,
     .plane_rotation = 0,
     .offset = 2,
     .offset_rotation = 0},
    {.port = 5,
     .plane = 0,
     .plane_rotation = 2,
     .offset = 0,
     .offset_rotation = 2},
};
const TiTable kPlanes[] = {
    {.owner = 1, .base = kTiNoBase, .rotation = 0},
    {.owner = 2, .base = 0, .rotation = 3},
    {.owner = 3, .base = kTiNoBase, .rotation = 0},
    {.owner = 4, .base = kTiNoBase, .rotation = 0},
};
const TiTable kOffsets[] = {
    {.owner = 1, .base = kTiNoBase, .rotation = 0},
    {.owner = 2, .base = 0, .rotation = 0},
    {.owner = 4, .base = kTiNoBase, .rotation = 0},
};

// v4 头的往返与带分界的单元码：exact 3、模 2、x 分界 7、y 分界 6 / 10。
void test_bands() {
    const std::vector<std::uint8_t> image =
        make_image(kSources, kPlanes, kOffsets, 7, 1);
    const TiMetadata metadata = parse_ti_header(image);
    check(metadata.x_band_count == 1U && metadata.x_bands[0] == 7U &&
              metadata.x_bands[1] == 0U && metadata.y_band_count == 2U &&
              metadata.y_bands[0] == 6U && metadata.y_bands[1] == 10U &&
              serialize_ti_header(metadata) ==
                  std::vector<std::uint8_t>(image.begin(),
                                            image.begin() + kTiHeaderBytes),
          "TI v4 header round trip keeps the band limits");
    check(ti_x_values(metadata) == 3U + 2U * 2U &&
              ti_y_values(metadata) == 3U + 3U * 2U,
          "each band adds modulo codes");
    const std::vector<std::size_t> x_codes = {0, 1, 2, 4, 3, 4,
                                              3, 6, 5, 6, 5, 6};
    const std::vector<std::size_t> y_codes = {0, 1, 2, 4, 3, 4, 5,
                                              6, 5, 6, 7, 8, 7, 8};
    bool codes = true;
    for (std::size_t distance = 0; distance < x_codes.size(); ++distance) {
        codes = codes && ti_x_code(metadata, distance) == x_codes[distance];
    }
    for (std::size_t distance = 0; distance < y_codes.size(); ++distance) {
        codes = codes && ti_y_code(metadata, distance) == y_codes[distance];
    }
    check(codes, "band codes: exact, then band * modulo + remainder");
    const TiMetadata plain = parse_ti_header(
        make_image(kSources, kPlanes, kOffsets, 7, 1, {}, false));
    check(plain.x_band_count == 0U && ti_x_code(plain, 7) == 3U + 1U &&
              ti_raw_cells(metadata) > ti_raw_cells(plain),
          "without bands the codes are v3's");
}

void test_validation() {
    const std::vector<std::uint8_t> good =
        make_image(kSources, kPlanes, kOffsets, 7, 1);
    check(error_of([&] { (void)TiImage{good}; }).empty(),
          "valid synthetic image loads");
    // 非法带分界（不大于 exact、不递增、超出网格、未用的分界不为 0）。
    for (const auto& [count, limits] :
         std::vector<std::pair<std::uint32_t, std::array<std::uint16_t, 4>>>{
             {1U, {3, 0, 0, 0}},
             {2U, {7, 7, 0, 0}},
             {1U, {12, 0, 0, 0}},
             {1U, {7, 9, 0, 0}},
             {5U, {5, 6, 7, 8}}}) {
        std::vector<std::uint8_t> bad = good;
        TiMetadata metadata = parse_ti_header(bad);
        metadata.x_band_count = count;
        metadata.x_bands = limits;
        const std::vector<std::uint8_t> header = serialize_ti_header(metadata);
        std::copy(header.begin(), header.end(), bad.begin());
        check(error_of([&] { (void)TiImage{bad}; }).find("dimensions") !=
                  std::string::npos,
              "invalid band limits are rejected");
    }
    std::vector<std::uint8_t> bad = good;
    bad[bad.size() - 1U] ^= 0x40U;
    check(error_of([&] { (void)TiImage{bad}; }).find("checksum") !=
              std::string::npos,
          "corrupted payload is rejected");
    bad = good;
    bad[8] ^= 0x01U;
    check(error_of([&] { (void)TiImage{bad}; }).find("version") !=
              std::string::npos,
          "format version mismatch is rejected");

    std::vector<TiSource> sources(std::begin(kSources), std::end(kSources));
    sources[2].offset = 3;
    check(error_of([&] {
              (void)TiImage{make_image(sources, kPlanes, kOffsets, 7, 1)};
          }).find("From port") != std::string::npos,
          "out-of-range offset table is rejected");
    sources.assign(std::begin(kSources), std::end(kSources));
    sources[4].port = 1;
    check(error_of([&] {
              (void)TiImage{make_image(sources, kPlanes, kOffsets, 7, 1)};
          }).find("From port") != std::string::npos,
          "duplicate From port is rejected");

    std::vector<TiTable> planes(std::begin(kPlanes), std::end(kPlanes));
    planes[0].base = 2;  // 0 <- 2，而 1 <- 0：基表 0 自身有基表
    planes[0].rotation = 0;
    check(error_of([&] {
              (void)TiImage{make_image(kSources, planes, kOffsets, 7, 1)};
          }).find("plane table") != std::string::npos,
          "nested residual base is rejected");
    planes.assign(std::begin(kPlanes), std::end(kPlanes));
    planes[3].base = 3;
    check(error_of([&] {
              (void)TiImage{make_image(kSources, planes, kOffsets, 7, 1)};
          }).find("plane table") != std::string::npos,
          "self residual base is rejected");
    std::vector<TiTable> offsets(std::begin(kOffsets), std::end(kOffsets));
    offsets[2].owner = 3;  // 端口 3 以轮换 5 借用，不是属主
    check(error_of([&] {
              (void)TiImage{make_image(kSources, kPlanes, offsets, 7, 1)};
          }).find("offset table") != std::string::npos,
          "table owner must use its table with rotation 0");
}

void test_coder_and_rotation() {
    const TiImage image(make_image(kSources, kPlanes, kOffsets, 7, 2));
    const std::size_t cells = image.metadata().cell_count;
    const TiOffsetCoder coder(image);
    std::mt19937 random(3);
    std::vector<std::uint8_t> row(cells);
    for (std::uint8_t& value : row) {
        value = static_cast<std::uint8_t>(random());
    }
    check(coder.decode(coder.encode(row)) == row,
          "offset cell delta round trip");
    check(
        ti_rotated_slot(3 * kTiLaneSlots + 5, 1) == 2 * kTiLaneSlots + 5 &&
            ti_rotated_slot(0 * kTiLaneSlots + 7, 2) == 6 * kTiLaneSlots + 7 &&
            ti_rotated_slot(4 * kTiLaneSlots, 0) == 4 * kTiLaneSlots,
        "lane rotation maps (l, k) to ((l - r) mod 8, k)");

    std::vector<std::uint16_t> values(3 * kTiGroupCount);
    for (std::uint16_t& value : values) {
        value = static_cast<std::uint16_t>(random());
    }
    std::vector<std::uint8_t> bytes(values.size() * 2U);
    ti_split_plane_bytes(values, bytes.data());
    std::vector<std::uint16_t> merged(values.size());
    ti_merge_plane_bytes(bytes.data(), merged);
    check(merged == values && bytes[0] == (values[0] & 0xFFU) &&
              bytes[values.size()] == (values[0] >> 8U),
          "plane byte split: low bytes first, then high bytes");
}

void test_resolved_tables(const std::filesystem::path& directory) {
    const TiImage image(make_image(kSources, kPlanes, kOffsets, 7, 4));
    const std::size_t cells = image.metadata().cell_count;
    const std::size_t values = image.layout().plane_values;
    const TiOffsetCoder coder(image);

    // 平面：合并字节，残差表再加上按轮换重排 lane 的基表。
    const auto merged = [&](std::size_t table) {
        std::vector<std::uint16_t> result(values);
        ti_merge_plane_bytes(image.plane_bytes(table).data(), result);
        return result;
    };
    check(image.plane_values(0) == merged(0), "base plane is the merged bytes");
    const std::vector<std::uint16_t> own = merged(1);
    const std::vector<std::uint16_t> base = merged(0);
    const std::vector<std::uint16_t> resolved = image.plane_values(1);
    bool planes_match = resolved.size() == values;
    for (std::size_t index = 0; planes_match && index < values; ++index) {
        const std::size_t lane = index % kTiGroupCount;
        const std::size_t from =
            index - lane + (lane + kTiGroupCount - 3U) % kTiGroupCount;
        planes_match = resolved[index] ==
                       static_cast<std::uint16_t>(own[index] + base[from]);
    }
    check(planes_match, "residual plane adds the rotated base plane");
    check(split_u16_bytes(ti_plane_residual(image, 1, 0, 3)) ==
              std::vector<std::uint8_t>(image.plane_bytes(1).begin(),
                                        image.plane_bytes(1).end()),
          "plane residual reproduces the stored residual bytes");

    // 偏移：无基表时为单元差分，有基表时为绝对值残差。
    const std::vector<std::uint8_t> absolute = image.offset_rows(0);
    bool decoded = true;
    for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
        const std::vector<std::uint8_t> row =
            coder.decode(image.offset_bytes(0).subspan(slot * cells, cells));
        decoded = decoded &&
                  std::equal(row.begin(), row.end(),
                             absolute.begin() +
                                 static_cast<std::ptrdiff_t>(slot * cells));
    }
    check(decoded, "offset rows undo the cell deltas");
    const std::vector<std::uint8_t> twin = image.offset_rows(1);
    bool residual = true;
    for (std::size_t index = 0; index < twin.size(); ++index) {
        residual = residual && twin[index] == static_cast<std::uint8_t>(
                                                  image.offset_bytes(1)[index] +
                                                  absolute[index]);
    }
    check(residual, "residual offsets add the base absolute offsets");
    const std::vector<std::uint8_t> stored(image.offset_bytes(1).begin(),
                                           image.offset_bytes(1).end());
    check(ti_offset_residual(image, 1, 0, 0, false) == stored,
          "offset residual reproduces the stored residual");
    const std::vector<std::uint8_t> rotated =
        ti_offset_residual(image, 2, 0, 5, false);
    const std::vector<std::uint8_t> other = image.offset_rows(2);
    bool rotation = true;
    for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
        const std::size_t from = ti_rotated_slot(slot, 5);
        for (std::size_t cell = 0; cell < cells; ++cell) {
            rotation = rotation && rotated[slot * cells + cell] ==
                                       static_cast<std::uint8_t>(
                                           other[slot * cells + cell] -
                                           absolute[from * cells + cell]);
        }
    }
    check(rotation, "offset residual reads the base at rotated slots");

    // 改写借用来源：校验和重算后可再读入；非法改写抛错且不改镜像。
    TiImage edited(make_image(kSources, kPlanes, kOffsets, 7, 4));
    TiSource source = *edited.source_of(3);
    source.offset = 0;
    source.offset_rotation = 1;
    edited.set_source(source);
    const std::filesystem::path path = directory / "edited.bin";
    edited.write(path);
    const TiImage reread = TiImage::read(path);
    const std::optional<TiSource> changed = reread.source_of(3);
    check(changed && changed->offset == 0 && changed->offset_rotation == 1 &&
              changed->plane == 2,
          "set_source rewrites the offset source and the checksum");
    const std::vector<std::uint8_t> before(edited.bytes().begin(),
                                           edited.bytes().end());
    TiSource owner = *edited.source_of(4);
    owner.offset_rotation = 3;
    check(error_of([&] { edited.set_source(owner); }).find("offset table") !=
                  std::string::npos &&
              std::equal(before.begin(), before.end(), edited.bytes().begin()),
          "invalid set_source is rejected and rolled back");
    check(u16_bytes(std::vector<std::uint16_t>{0x1234U, 0xABCDU}) ==
              std::vector<std::uint8_t>{0x34, 0x12, 0xCD, 0xAB},
          "u16_bytes is little endian");
}

// 独立的参考实现：每个 From 端口、每个远场位移、每个 To 端口（到达代价
// [port][slot]）的 W 模型最小值，与运行期相同的饱和加法；不可达为 0xFFFF。
std::vector<std::uint32_t> w_model_costs(const TiImage& image,
                                         std::span<const PortId> to_ports) {
    const TiMetadata& metadata = image.metadata();
    const TiLayout& layout = image.layout();
    const std::size_t cells = metadata.cell_count;
    const std::vector<std::uint16_t> bins = image.distance_bins();
    const std::vector<std::uint16_t> cell_map = ti_cell_map(metadata, bins);
    const int max_x = static_cast<int>(metadata.grid_width) - 1;
    const int max_y = static_cast<int>(metadata.grid_height) - 1;
    const auto arrival = [&](PortId port, std::size_t slot) {
        const std::size_t at = kTiHeaderBytes + layout.arrivals +
                               (std::size_t{port} * kTiSlots + slot) * 2U;
        return static_cast<std::uint32_t>(image.bytes()[at] |
                                          (image.bytes()[at + 1U] << 8U));
    };
    std::vector<std::uint32_t> costs;
    for (const TiSource& source : image.sources()) {
        std::vector<std::uint16_t> plane = image.plane_values(source.plane);
        decode_plane_rows(plane, layout.plane_width * kTiGroupCount,
                          layout.plane_height, static_cast<std::size_t>(max_y),
                          kPlaneRowLag);
        const std::vector<std::uint8_t> offsets =
            image.offset_rows(source.offset);
        for (int dy = -max_y; dy <= max_y; ++dy) {
            for (int dx = -max_x; dx <= max_x; ++dx) {
                if (ti_near(dx, dy)) {
                    continue;
                }
                const std::size_t position =
                    static_cast<std::size_t>(dy + max_y) * layout.plane_width +
                    static_cast<std::size_t>(dx + max_x);
                const std::size_t cell =
                    cell_map[ti_raw_cell(dx, dy, metadata, bins)];
                for (const PortId port : to_ports) {
                    std::uint32_t best = kTiMissing;
                    for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
                        const std::uint32_t cost = arrival(port, slot);
                        if (cost == kTiMissing) {
                            continue;
                        }
                        const std::uint32_t base =
                            plane[position * kTiGroupCount +
                                  ti_rotated_lane(slot / kTiLaneSlots,
                                                  source.plane_rotation)];
                        const std::uint32_t offset =
                            offsets[ti_rotated_slot(slot,
                                                    source.offset_rotation) *
                                        cells +
                                    cell];
                        const std::uint32_t partial =
                            std::min<std::uint32_t>(base + offset, kTiMissing);
                        best = std::min(best, std::min<std::uint32_t>(
                                                  partial + cost, kTiMissing));
                    }
                    costs.push_back(best);
                }
            }
        }
    }
    return costs;
}

void test_canonicalization() {
    // 到达代价：端口 0 在 lane 1 与 6 上、端口 1 只在 lane 3 上（两者是目标），
    // 端口 2 落在 3 个 lane 上（不能作 TI To 端口），端口 3 不在目标列表里；
    // 其余缺失。代价小，使不同槽位都有机会取得最小值。
    std::vector<std::uint16_t> arrivals(6 * kTiSlots, kTiMissing);
    std::mt19937 random(11);
    const auto fill = [&](std::size_t port, std::size_t lane) {
        for (std::size_t slot = 0; slot < 10U; ++slot) {
            arrivals[port * kTiSlots + lane * kTiLaneSlots + slot] =
                static_cast<std::uint16_t>(random() % 300U);
        }
    };
    fill(0, 1);
    fill(0, 6);
    fill(1, 3);
    fill(2, 0);
    fill(2, 2);
    fill(2, 5);
    fill(3, 4);
    TiImage image(make_image(kSources, kPlanes, kOffsets, 7, 5, arrivals));
    const std::vector<PortId> targets = {0, 1};
    const std::vector<std::uint32_t> before = w_model_costs(image, targets);
    std::vector<std::vector<std::uint8_t>> old_rows;
    for (std::size_t table = 0; table < image.offset_count(); ++table) {
        old_rows.push_back(image.offset_rows(table));
    }
    const auto zero_bytes = [](std::span<const std::uint8_t> bytes) {
        return static_cast<std::size_t>(
            std::count(bytes.begin(), bytes.end(), std::uint8_t{0}));
    };
    const std::size_t zeros_before = zero_bytes(image.offset_bytes(0));
    const TiCanonicalStats stats =
        image.canonicalize_offsets(std::vector<PortId>{0, 1, 2}, 2);
    check(stats.targets == 2U && stats.needed < stats.entries &&
              stats.needed > 0U,
          "canonicalization keeps only the minimizing offset entries");
    const TiImage reread(
        std::vector<std::uint8_t>(image.bytes().begin(), image.bytes().end()));
    check(w_model_costs(reread, targets) == before,
          "canonicalization keeps every W-model cost of the target ports");
    bool raised = true;
    std::size_t changed = 0;
    for (std::size_t table = 0; table < reread.offset_count(); ++table) {
        const std::vector<std::uint8_t> rows = reread.offset_rows(table);
        for (std::size_t index = 0; index < rows.size(); ++index) {
            raised = raised && rows[index] >= old_rows[table][index];
            changed += rows[index] != old_rows[table][index] ? 1U : 0U;
        }
    }
    check(raised && changed > 0U, "canonicalization only raises offsets");
    // 无基表的表：未保留的项差分后为 0（预测值小于原值时调到 255，随机
    // 数据上约占一半）。
    const std::span<const std::uint8_t> stored = reread.offset_bytes(0);
    check(zero_bytes(stored) > zeros_before + stored.size() / 8U,
          "canonical offsets turn into zero cell deltas");
    const TiLayout& layout = reread.layout();
    bool cleared = true;
    bool kept = true;
    for (std::size_t port = 0; port < 6U; ++port) {
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            const std::size_t at = kTiHeaderBytes + layout.arrivals +
                                   (port * kTiSlots + slot) * 2U;
            const auto value = static_cast<std::uint16_t>(
                reread.bytes()[at] | (reread.bytes()[at + 1U] << 8U));
            if (port < 2U) {
                kept = kept && value == arrivals[port * kTiSlots + slot];
            } else {
                cleared = cleared && value == kTiMissing;
            }
        }
    }
    check(kept && cleared,
          "canonicalization clears the arrivals of non-target ports");
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::cerr << "usage: test_ti_image <tmp-dir>\n";
        return 2;
    }
    try {
        const std::filesystem::path directory = argv[1];
        std::filesystem::create_directories(directory);
        test_bands();
        test_validation();
        test_coder_and_rotation();
        test_resolved_tables(directory);
        test_canonicalization();
    } catch (const std::exception& error) {
        std::cerr << "FAILED with exception: " << error.what() << '\n';
        return 1;
    }
    if (failures != 0) {
        std::cerr << failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "ti image tests passed\n";
    return 0;
}
