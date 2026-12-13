#include "vtr_exact/ti_image.hpp"

// ti_tables.bin 原始镜像的离线读写与改写（见 ti_image.hpp）。

#include <algorithm>
#include <array>
#include <atomic>
#include <exception>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "vtr_exact/lookahead_format.hpp"

namespace vtr_exact {
namespace {

constexpr std::size_t kU16 = sizeof(std::uint16_t);

// 在 threads 个线程里对 [0, count) 逐个调用 task；任一任务抛出异常时尽快
// 停止并重新抛出。
template <typename Task>
void parallel_indices(std::size_t count, unsigned threads, Task task) {
    std::atomic<std::size_t> next{0};
    std::mutex mutex;
    std::exception_ptr error;
    const auto worker = [&] {
        try {
            for (std::size_t index = next++; index < count; index = next++) {
                task(index);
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

// 规范化的目标 To 端口：到达线所在的 lane（1～2 个）与各 lane 24 个槽位的
// 到达代价。
struct CanonicalTarget {
    std::size_t lanes{};
    std::array<std::size_t, 2> lane{};
    std::array<std::array<std::uint16_t, kTiLaneSlots>, 2> cost{};
};

[[nodiscard]] std::uint16_t load_u16(const std::uint8_t* bytes) noexcept {
    return static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8U));
}

void store_u16(std::uint8_t* bytes, std::uint16_t value) noexcept {
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFU);
    bytes[1] = static_cast<std::uint8_t>(value >> 8U);
}

}  // namespace

TiImage::TiImage(std::vector<std::uint8_t> bytes) : bytes_(std::move(bytes)) {
    metadata_ = parse_ti_header(bytes_);
    if (metadata_.group_count != kTiGroupCount ||
        metadata_.lane_slots != kTiLaneSlots ||
        metadata_.near_radius != static_cast<std::uint32_t>(kTiNearRadius) ||
        metadata_.plane_count == 0 || metadata_.plane_count >= kTiNoBase ||
        metadata_.offset_count == 0 || metadata_.offset_count >= kTiNoBase ||
        metadata_.source_count == 0 || metadata_.distance_bins == 0 ||
        metadata_.grid_width == 0 || metadata_.grid_height == 0 ||
        !ti_axes_valid(metadata_)) {
        throw DataError("TI image dimensions are invalid");
    }
    layout_ = ti_layout(metadata_);
    if (metadata_.payload_bytes != bytes_.size() - kTiHeaderBytes ||
        layout_.total != metadata_.payload_bytes) {
        throw DataError("TI image payload size is invalid");
    }
    if (lookahead_checksum(payload()) != metadata_.payload_checksum) {
        throw DataError("TI image payload checksum failed");
    }
    const std::vector<std::uint16_t> bins = distance_bins();
    if (std::any_of(bins.begin(), bins.end(), [this](std::uint16_t bin) {
            return bin >= metadata_.distance_bins;
        })) {
        throw DataError("TI image distance bin is out of range");
    }
    const std::vector<std::uint16_t> cells = ti_cell_map(metadata_, bins);
    if (static_cast<std::size_t>(
            std::count_if(cells.begin(), cells.end(), [](std::uint16_t cell) {
                return cell != kTiNoCell;
            })) != metadata_.cell_count) {
        throw DataError("TI image far-field cell count is invalid");
    }
    validate_tables();
}

void TiImage::validate_tables() const {
    std::vector<bool> used(metadata_.port_count, false);
    for (const TiSource& source : sources()) {
        if (source.port >= metadata_.port_count || used[source.port] ||
            source.plane >= metadata_.plane_count ||
            source.plane_rotation >= kTiGroupCount ||
            source.offset >= metadata_.offset_count ||
            source.offset_rotation >= kTiGroupCount) {
            throw DataError("TI image From port table is invalid");
        }
        used[source.port] = true;
    }
    const auto check = [this](std::size_t count, auto&& table_of,
                              auto&& uses_own, const char* what) {
        for (std::size_t table = 0; table < count; ++table) {
            const TiTable entry = table_of(table);
            const bool base_valid =
                entry.base == kTiNoBase
                    ? entry.rotation == 0U
                    : entry.base < count && entry.base != table &&
                          entry.rotation < kTiGroupCount &&
                          table_of(entry.base).base == kTiNoBase;
            const std::optional<TiSource> owner = source_of(entry.owner);
            if (!base_valid || !owner || !uses_own(*owner, table)) {
                throw DataError(std::string("TI image ") + what +
                                " table is invalid");
            }
        }
    };
    check(
        metadata_.plane_count,
        [this](std::size_t table) {
            return table_at(layout_.plane_tables +
                            table * kTiTableFields * kU16);
        },
        [](const TiSource& owner, std::size_t table) {
            return owner.plane == table && owner.plane_rotation == 0U;
        },
        "plane");
    check(
        metadata_.offset_count,
        [this](std::size_t table) {
            return table_at(layout_.offset_tables +
                            table * kTiTableFields * kU16);
        },
        [](const TiSource& owner, std::size_t table) {
            return owner.offset == table && owner.offset_rotation == 0U;
        },
        "offset");
}

TiImage TiImage::read(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input || input.tellg() < 0) {
        throw DataError(path.string() + ": cannot read TI image");
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(input.tellg()));
    input.seekg(0);
    if (!input.read(reinterpret_cast<char*>(bytes.data()),
                    static_cast<std::streamsize>(bytes.size()))) {
        throw DataError(path.string() + ": cannot read TI image");
    }
    try {
        return TiImage(std::move(bytes));
    } catch (const DataError& error) {
        throw DataError(path.string() + ": " + error.what());
    }
}

void TiImage::write(const std::filesystem::path& path) const {
    const std::filesystem::path temporary = path.string() + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        output.write(reinterpret_cast<const char*>(bytes_.data()),
                     static_cast<std::streamsize>(bytes_.size()));
        output.close();
        if (!output) {
            throw DataError(temporary.string() +
                            ": failed while writing TI image");
        }
    }
    std::filesystem::rename(temporary, path);
}

std::uint16_t TiImage::payload_u16(std::size_t offset) const {
    return load_u16(bytes_.data() + kTiHeaderBytes + offset);
}

void TiImage::store_payload_u16(std::size_t offset, std::uint16_t value) {
    store_u16(bytes_.data() + kTiHeaderBytes + offset, value);
}

TiTable TiImage::table_at(std::size_t offset) const {
    return {.owner = payload_u16(offset),
            .base = payload_u16(offset + kU16),
            .rotation = payload_u16(offset + 2U * kU16)};
}

void TiImage::check_plane(std::size_t table) const {
    if (table >= metadata_.plane_count) {
        throw DataError("TI plane table index is out of range");
    }
}

void TiImage::check_offset(std::size_t table) const {
    if (table >= metadata_.offset_count) {
        throw DataError("TI offset table index is out of range");
    }
}

std::vector<TiSource> TiImage::sources() const {
    std::vector<TiSource> result(metadata_.source_count);
    for (std::size_t index = 0; index < result.size(); ++index) {
        const std::size_t base =
            layout_.sources + index * kTiSourceFields * kU16;
        result[index] = {.port = payload_u16(base),
                         .plane = payload_u16(base + kU16),
                         .plane_rotation = payload_u16(base + 2U * kU16),
                         .offset = payload_u16(base + 3U * kU16),
                         .offset_rotation = payload_u16(base + 4U * kU16)};
    }
    return result;
}

std::optional<TiSource> TiImage::source_of(PortId port) const {
    for (const TiSource& source : sources()) {
        if (source.port == port) {
            return source;
        }
    }
    return std::nullopt;
}

TiTable TiImage::plane_table(std::size_t table) const {
    check_plane(table);
    return table_at(layout_.plane_tables + table * kTiTableFields * kU16);
}

TiTable TiImage::offset_table(std::size_t table) const {
    check_offset(table);
    return table_at(layout_.offset_tables + table * kTiTableFields * kU16);
}

std::optional<std::size_t> TiImage::plane_table_of(PortId owner) const {
    for (std::size_t table = 0; table < metadata_.plane_count; ++table) {
        if (plane_table(table).owner == owner) {
            return table;
        }
    }
    return std::nullopt;
}

std::optional<std::size_t> TiImage::offset_table_of(PortId owner) const {
    for (std::size_t table = 0; table < metadata_.offset_count; ++table) {
        if (offset_table(table).owner == owner) {
            return table;
        }
    }
    return std::nullopt;
}

std::vector<std::uint16_t> TiImage::distance_bins() const {
    std::vector<std::uint16_t> result(ti_distance_span(metadata_));
    for (std::size_t index = 0; index < result.size(); ++index) {
        result[index] = payload_u16(layout_.distance_bin + index * kU16);
    }
    return result;
}

std::vector<std::uint16_t> TiImage::wire_slots() const {
    std::vector<std::uint16_t> result(metadata_.wire_count);
    for (std::size_t index = 0; index < result.size(); ++index) {
        result[index] = payload_u16(layout_.wire_slot + index * kU16);
    }
    return result;
}

std::span<const std::uint8_t> TiImage::plane_bytes(std::size_t table) const {
    check_plane(table);
    const std::size_t size = layout_.plane_values * kU16;
    return payload().subspan(layout_.planes + table * size, size);
}

std::span<const std::uint8_t> TiImage::near_bytes(std::size_t table) const {
    check_plane(table);
    const std::size_t size = layout_.near_values * kU16;
    return payload().subspan(layout_.near + table * size, size);
}

std::span<const std::uint8_t> TiImage::offset_bytes(std::size_t table) const {
    check_offset(table);
    return payload().subspan(layout_.offsets + table * layout_.offset_bytes,
                             layout_.offset_bytes);
}

std::vector<std::uint16_t> TiImage::plane_values(std::size_t table) const {
    std::vector<std::uint16_t> values(layout_.plane_values);
    ti_merge_plane_bytes(plane_bytes(table).data(), values);
    const TiTable entry = plane_table(table);
    if (entry.base != kTiNoBase) {
        std::vector<std::uint16_t> base(layout_.plane_values);
        ti_merge_plane_bytes(plane_bytes(entry.base).data(), base);
        ti_apply_plane_base(values, base, entry.rotation, true);
    }
    return values;
}

std::vector<std::uint8_t> TiImage::offset_rows(std::size_t table) const {
    const std::size_t cells = metadata_.cell_count;
    const TiOffsetCoder coder(*this);
    const TiTable entry = offset_table(table);
    const std::span<const std::uint8_t> stored = offset_bytes(table);
    std::vector<std::uint8_t> result(stored.begin(), stored.end());
    if (entry.base == kTiNoBase) {
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            const std::vector<std::uint8_t> row =
                coder.decode(stored.subspan(slot * cells, cells));
            std::copy(
                row.begin(), row.end(),
                result.begin() + static_cast<std::ptrdiff_t>(slot * cells));
        }
        return result;
    }
    const std::vector<std::uint8_t> base = offset_rows(entry.base);
    for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
        const std::size_t from = ti_rotated_slot(slot, entry.rotation);
        for (std::size_t cell = 0; cell < cells; ++cell) {
            result[slot * cells + cell] = static_cast<std::uint8_t>(
                result[slot * cells + cell] + base[from * cells + cell]);
        }
    }
    return result;
}

void TiImage::set_source(const TiSource& source) {
    const std::vector<TiSource> all = sources();
    const auto found = std::find_if(
        all.begin(), all.end(),
        [&](const TiSource& entry) { return entry.port == source.port; });
    if (found == all.end()) {
        throw DataError("TI image has no From port " +
                        std::to_string(source.port));
    }
    const std::vector<std::uint8_t> backup = bytes_;
    const std::size_t base =
        layout_.sources +
        static_cast<std::size_t>(found - all.begin()) * kTiSourceFields * kU16;
    store_payload_u16(base + kU16, source.plane);
    store_payload_u16(base + 2U * kU16, source.plane_rotation);
    store_payload_u16(base + 3U * kU16, source.offset);
    store_payload_u16(base + 4U * kU16, source.offset_rotation);
    try {
        validate_tables();
    } catch (const DataError&) {
        bytes_ = backup;
        throw;
    }
    update_checksum();
}

TiCanonicalStats TiImage::canonicalize_offsets(std::span<const PortId> to_ports,
                                               unsigned threads) {
    const std::size_t cells = metadata_.cell_count;
    const std::size_t ports = metadata_.port_count;
    const std::size_t width = layout_.plane_width;
    const std::size_t height = layout_.plane_height;
    const int center_x = static_cast<int>(metadata_.grid_width) - 1;
    const int center_y = static_cast<int>(metadata_.grid_height) - 1;
    const std::vector<std::uint16_t> bins = distance_bins();
    const std::vector<std::uint16_t> cell_map = ti_cell_map(metadata_, bins);
    std::vector<std::uint16_t> cell_of(width * height, kTiNoCell);
    for (std::size_t position = 0; position < cell_of.size(); ++position) {
        const int dx = static_cast<int>(position % width) - center_x;
        const int dy = static_cast<int>(position / width) - center_y;
        if (!ti_near(dx, dy)) {
            cell_of[position] = cell_map[ti_raw_cell(dx, dy, metadata_, bins)];
        }
    }

    // 目标：与运行期 TiTables 的规则相同（到达线落在至多 2 个 lane 上）。
    std::vector<bool> keep(ports, false);
    for (const PortId port : to_ports) {
        if (port < ports) {
            keep[port] = true;
        }
    }
    std::vector<CanonicalTarget> targets;
    for (std::size_t port = 0; port < ports; ++port) {
        if (!keep[port]) {
            continue;
        }
        CanonicalTarget target;
        bool usable = true;
        for (std::size_t lane = 0; lane < kTiGroupCount && usable; ++lane) {
            std::array<std::uint16_t, kTiLaneSlots> costs{};
            bool any = false;
            for (std::size_t slot = 0; slot < kTiLaneSlots; ++slot) {
                costs[slot] = payload_u16(
                    layout_.arrivals +
                    (port * kTiSlots + lane * kTiLaneSlots + slot) * kU16);
                any = any || costs[slot] != kTiMissing;
            }
            if (!any) {
                continue;
            }
            if (target.lanes == 2U) {
                usable = false;
                break;
            }
            target.lane[target.lanes] = lane;
            target.cost[target.lanes] = costs;
            ++target.lanes;
        }
        if (usable && target.lanes != 0U) {
            targets.push_back(target);
        } else {
            keep[port] = false;
        }
    }

    // 每张偏移表的绝对值 [slot][cell] 与必需项标记（同一布局）。
    const std::size_t tables = metadata_.offset_count;
    std::vector<std::vector<std::uint8_t>> absolute(tables);
    for (std::size_t table = 0; table < tables; ++table) {
        absolute[table] = offset_rows(table);
    }
    std::vector<std::vector<std::uint8_t>> needed(
        tables, std::vector<std::uint8_t>(kTiSlots * cells, 0));
    const std::vector<TiSource> readers = sources();
    std::mutex mutex;
    parallel_indices(readers.size(), threads, [&](std::size_t index) {
        const TiSource& source = readers[index];
        std::vector<std::uint16_t> plane = plane_values(source.plane);
        decode_plane_rows(plane, width * kTiGroupCount, height,
                          static_cast<std::size_t>(center_y), kPlaneRowLag);
        // 偏移转置为 [cell][slot]：一个位移只读一条 192 字节记录。
        const std::vector<std::uint8_t>& rows = absolute[source.offset];
        std::vector<std::uint8_t> records(cells * kTiSlots);
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            for (std::size_t cell = 0; cell < cells; ++cell) {
                records[cell * kTiSlots + slot] = rows[slot * cells + cell];
            }
        }
        std::vector<std::uint8_t> marks(cells * kTiSlots, 0);  // [cell][slot]
        std::array<std::size_t, kTiGroupCount> plane_lane{};
        std::array<std::size_t, kTiGroupCount> offset_lane{};
        for (std::size_t lane = 0; lane < kTiGroupCount; ++lane) {
            plane_lane[lane] = ti_rotated_lane(lane, source.plane_rotation);
            offset_lane[lane] = ti_rotated_lane(lane, source.offset_rotation);
        }
        for (std::size_t position = 0; position < cell_of.size(); ++position) {
            const std::uint16_t cell = cell_of[position];
            if (cell == kTiNoCell) {
                continue;
            }
            const std::uint16_t* const record =
                plane.data() + position * kTiGroupCount;
            const std::uint8_t* const offsets =
                records.data() + std::size_t{cell} * kTiSlots;
            std::uint8_t* const mark =
                marks.data() + std::size_t{cell} * kTiSlots;
            for (const CanonicalTarget& target : targets) {
                std::array<std::array<std::uint16_t, kTiLaneSlots>, 2> values{};
                std::uint32_t best = kTiMissing;
                for (std::size_t k = 0; k < target.lanes; ++k) {
                    const std::uint32_t base =
                        record[plane_lane[target.lane[k]]];
                    const std::uint8_t* const lane_offsets =
                        offsets + offset_lane[target.lane[k]] * kTiLaneSlots;
                    for (std::size_t slot = 0; slot < kTiLaneSlots; ++slot) {
                        const std::uint32_t partial = std::min<std::uint32_t>(
                            base + lane_offsets[slot], kTiMissing);
                        const std::uint32_t value = std::min<std::uint32_t>(
                            partial + target.cost[k][slot], kTiMissing);
                        values[k][slot] = static_cast<std::uint16_t>(value);
                        best = std::min(best, value);
                    }
                }
                if (best >= kTiMissing) {
                    continue;
                }
                for (std::size_t k = 0; k < target.lanes; ++k) {
                    std::uint8_t* const lane_mark =
                        mark + offset_lane[target.lane[k]] * kTiLaneSlots;
                    for (std::size_t slot = 0; slot < kTiLaneSlots; ++slot) {
                        if (values[k][slot] == best) {
                            lane_mark[slot] = 1;
                        }
                    }
                }
            }
        }
        const std::lock_guard lock(mutex);
        std::vector<std::uint8_t>& table = needed[source.offset];
        for (std::size_t cell = 0; cell < cells; ++cell) {
            for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
                table[slot * cells + cell] |= marks[cell * kTiSlots + slot];
            }
        }
    });

    // 改写：基表（单元差分）先做，残差表随后按改写后的基表做。
    TiCanonicalStats stats;
    stats.targets = targets.size();
    const TiOffsetCoder coder(*this);
    std::uint8_t* const payload_bytes = bytes_.data() + kTiHeaderBytes;
    for (const bool residual : {false, true}) {
        for (std::size_t table = 0; table < tables; ++table) {
            const TiTable entry = offset_table(table);
            if ((entry.base != kTiNoBase) != residual) {
                continue;
            }
            std::vector<std::uint8_t>& rows = absolute[table];
            std::uint8_t* const stored =
                payload_bytes + layout_.offsets + table * layout_.offset_bytes;
            for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
                std::uint8_t* const row = rows.data() + slot * cells;
                const std::uint8_t* const need =
                    needed[table].data() + slot * cells;
                const std::uint8_t* const base =
                    residual ? absolute[entry.base].data() +
                                   ti_rotated_slot(slot, entry.rotation) * cells
                             : nullptr;
                for (std::size_t cell = 0; cell < cells; ++cell) {
                    ++stats.entries;
                    if (need[cell] != 0U) {
                        ++stats.needed;
                        continue;
                    }
                    unsigned target = 0;
                    if (residual) {
                        target = base[cell];
                    } else {
                        // 预测单元编号更小，已经改写过。
                        const std::uint16_t y = coder.predictors().y[cell];
                        const std::uint16_t bin = coder.predictors().bin[cell];
                        const std::uint16_t y_of_bin =
                            bin == kTiNoCell ? kTiNoCell
                                             : coder.predictors().y[bin];
                        const unsigned at_y = y == kTiNoCell ? 0U : row[y];
                        const unsigned at_bin =
                            bin == kTiNoCell ? 0U : row[bin];
                        const unsigned at_both =
                            y_of_bin == kTiNoCell ? 0U : row[y_of_bin];
                        target = (at_y + at_bin - at_both) & 0xFFU;
                    }
                    if (target < row[cell]) {
                        target = 0xFFU;
                    }
                    row[cell] = static_cast<std::uint8_t>(target);
                }
                std::vector<std::uint8_t> coded(row, row + cells);
                if (residual) {
                    for (std::size_t cell = 0; cell < cells; ++cell) {
                        coded[cell] =
                            static_cast<std::uint8_t>(row[cell] - base[cell]);
                    }
                } else {
                    coded = coder.encode(coded);
                }
                std::copy(coded.begin(), coded.end(), stored + slot * cells);
            }
        }
    }
    for (std::size_t port = 0; port < ports; ++port) {
        if (keep[port]) {
            continue;
        }
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            store_payload_u16(
                layout_.arrivals + (port * kTiSlots + slot) * kU16, kTiMissing);
        }
    }
    update_checksum();
    return stats;
}

void TiImage::update_checksum() {
    metadata_.payload_checksum = lookahead_checksum(payload());
    const std::vector<std::uint8_t> header = serialize_ti_header(metadata_);
    std::copy(header.begin(), header.end(), bytes_.begin());
}

TiOffsetCoder::TiOffsetCoder(const TiImage& image)
    : predictors_(ti_offset_predictors(
          image.metadata(),
          ti_cell_map(image.metadata(), image.distance_bins()))) {}

std::vector<std::uint8_t> TiOffsetCoder::decode(
    std::span<const std::uint8_t> coded) const {
    const std::size_t cells = predictors_.y.size();
    if (coded.size() != cells) {
        throw DataError("TI offset row has the wrong length");
    }
    // 预测单元编号都更小：按单元顺序先还原距离段差分，再还原 y 码差分。
    std::vector<std::uint8_t> partial(cells);
    for (std::size_t cell = 0; cell < cells; ++cell) {
        const std::uint16_t bin = predictors_.bin[cell];
        partial[cell] = static_cast<std::uint8_t>(
            coded[cell] + (bin == kTiNoCell ? 0U : partial[bin]));
    }
    std::vector<std::uint8_t> absolute(cells);
    for (std::size_t cell = 0; cell < cells; ++cell) {
        const std::uint16_t y = predictors_.y[cell];
        absolute[cell] = static_cast<std::uint8_t>(
            partial[cell] + (y == kTiNoCell ? 0U : absolute[y]));
    }
    return absolute;
}

std::vector<std::uint8_t> TiOffsetCoder::encode(
    std::span<const std::uint8_t> absolute) const {
    const std::size_t cells = predictors_.y.size();
    if (absolute.size() != cells) {
        throw DataError("TI offset row has the wrong length");
    }
    std::vector<std::uint8_t> partial(cells);
    for (std::size_t cell = 0; cell < cells; ++cell) {
        const std::uint16_t y = predictors_.y[cell];
        partial[cell] = static_cast<std::uint8_t>(
            absolute[cell] - (y == kTiNoCell ? 0U : absolute[y]));
    }
    std::vector<std::uint8_t> coded(cells);
    for (std::size_t cell = 0; cell < cells; ++cell) {
        const std::uint16_t bin = predictors_.bin[cell];
        coded[cell] = static_cast<std::uint8_t>(
            partial[cell] - (bin == kTiNoCell ? 0U : partial[bin]));
    }
    return coded;
}

std::vector<std::uint8_t> ti_offset_residual(const TiImage& image,
                                             std::size_t table,
                                             std::size_t base,
                                             unsigned rotation, bool coded) {
    const std::size_t cells = image.metadata().cell_count;
    const TiOffsetCoder coder(image);
    const std::vector<std::uint8_t> own = image.offset_rows(table);
    const std::vector<std::uint8_t> other = image.offset_rows(base);
    std::vector<std::uint8_t> result;
    result.reserve(kTiSlots * cells);
    for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
        const std::size_t from = ti_rotated_slot(slot, rotation);
        std::vector<std::uint8_t> difference(cells);
        for (std::size_t cell = 0; cell < cells; ++cell) {
            difference[cell] = static_cast<std::uint8_t>(
                own[slot * cells + cell] - other[from * cells + cell]);
        }
        if (coded) {
            difference = coder.encode(difference);
        }
        result.insert(result.end(), difference.begin(), difference.end());
    }
    return result;
}

std::vector<std::uint8_t> ti_plane_residual(const TiImage& image,
                                            std::size_t table, std::size_t base,
                                            unsigned rotation) {
    std::vector<std::uint16_t> own = image.plane_values(table);
    ti_apply_plane_base(own, image.plane_values(base), rotation, false);
    return u16_bytes(own);
}

std::vector<std::uint8_t> u16_bytes(std::span<const std::uint16_t> values) {
    std::vector<std::uint8_t> result(values.size() * kU16);
    for (std::size_t index = 0; index < values.size(); ++index) {
        store_u16(result.data() + index * kU16, values[index]);
    }
    return result;
}

std::vector<std::uint8_t> split_u16_bytes(
    std::span<const std::uint8_t> values) {
    if (values.size() % kU16 != 0U) {
        throw DataError("uint16 byte sequence has an odd length");
    }
    const std::size_t count = values.size() / kU16;
    std::vector<std::uint8_t> result(values.size());
    for (std::size_t index = 0; index < count; ++index) {
        result[index] = values[index * kU16];
        result[count + index] = values[index * kU16 + 1U];
    }
    return result;
}

}  // namespace vtr_exact
