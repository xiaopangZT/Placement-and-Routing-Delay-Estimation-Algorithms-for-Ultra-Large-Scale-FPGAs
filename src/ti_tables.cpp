#include "vtr_exact/ti_tables.hpp"

// 校验 ti_tables.bin、建立端口索引、To 端口到达代价与远场单元小表，
// 并原地还原平面、近场与偏移。

#include <algorithm>
#include <array>
#include <bit>
#include <memory>
#include <new>
#include <string>

#include "vtr_exact/lookahead_format.hpp"

namespace vtr_exact {
namespace {

// 偏移表的 [slot][cell]（uint8）转置为每个单元一条 kTiSlots 字节的记录。
// SSE2 按 16 个单元 × 16 个槽位成块转置（逐字节转置时启动要多 0.17 s，
// 竞争下多 0.4 s），不足 16 个单元的尾部逐字节。
void transpose_offsets(const std::uint8_t* block, std::uint8_t* records,
                       std::size_t cells) noexcept {
    static_assert(kTiSlots % 16U == 0U);
    std::size_t first = 0;
#if defined(__SSE2__)
    for (; first + 16U <= cells; first += 16U) {
        for (std::size_t slot = 0; slot < kTiSlots; slot += 16U) {
            // rows[i] = 槽位 slot + i 的 16 个单元；四轮 unpack 后 rows[j]
            // = 单元 first + j 的 16 个槽位。
            __m128i rows[16];
            for (std::size_t i = 0; i < 16U; ++i) {
                rows[i] = _mm_loadu_si128(reinterpret_cast<const __m128i*>(
                    block + (slot + i) * cells + first));
            }
            __m128i pairs[16];  // 两行交错：[2i] 单元 0～7，[2i + 1] 单元 8～15
            for (std::size_t i = 0; i < 8U; ++i) {
                pairs[2 * i] = _mm_unpacklo_epi8(rows[2 * i], rows[2 * i + 1]);
                pairs[2 * i + 1] =
                    _mm_unpackhi_epi8(rows[2 * i], rows[2 * i + 1]);
            }
            __m128i quads[16];  // [4i + q]：第 i 组四行的单元 4q～4q+3
            for (std::size_t i = 0; i < 4U; ++i) {
                quads[4 * i] =
                    _mm_unpacklo_epi16(pairs[4 * i], pairs[4 * i + 2]);
                quads[4 * i + 1] =
                    _mm_unpackhi_epi16(pairs[4 * i], pairs[4 * i + 2]);
                quads[4 * i + 2] =
                    _mm_unpacklo_epi16(pairs[4 * i + 1], pairs[4 * i + 3]);
                quads[4 * i + 3] =
                    _mm_unpackhi_epi16(pairs[4 * i + 1], pairs[4 * i + 3]);
            }
            for (std::size_t q = 0; q < 4U; ++q) {
                const __m128i low_top =
                    _mm_unpacklo_epi32(quads[q], quads[4 + q]);
                const __m128i high_top =
                    _mm_unpackhi_epi32(quads[q], quads[4 + q]);
                const __m128i low_bottom =
                    _mm_unpacklo_epi32(quads[8 + q], quads[12 + q]);
                const __m128i high_bottom =
                    _mm_unpackhi_epi32(quads[8 + q], quads[12 + q]);
                rows[4 * q] = _mm_unpacklo_epi64(low_top, low_bottom);
                rows[4 * q + 1] = _mm_unpackhi_epi64(low_top, low_bottom);
                rows[4 * q + 2] = _mm_unpacklo_epi64(high_top, high_bottom);
                rows[4 * q + 3] = _mm_unpackhi_epi64(high_top, high_bottom);
            }
            for (std::size_t j = 0; j < 16U; ++j) {
                _mm_storeu_si128(reinterpret_cast<__m128i*>(
                                     records + (first + j) * kTiSlots + slot),
                                 rows[j]);
            }
        }
    }
#endif
    for (std::size_t cell = first; cell < cells; ++cell) {
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            records[cell * kTiSlots + slot] = block[slot * cells + cell];
        }
    }
}

// 平面表或偏移表的描述：[table][3] = 属主端口、残差基表、基表轮换。基表
// 自身不能再有基表（加载时一次还原）。
void check_tables(std::span<const std::uint16_t> tables, std::size_t count,
                  std::size_t port_count, const char* what) {
    for (std::size_t table = 0; table < count; ++table) {
        const std::uint16_t* const fields =
            tables.data() + table * kTiTableFields;
        const std::uint16_t base = fields[1];
        const bool valid =
            fields[0] < port_count &&
            (base == kTiNoBase
                 ? fields[2] == 0U
                 : base < count && base != table && fields[2] < kTiGroupCount &&
                       tables[std::size_t{base} * kTiTableFields + 1U] ==
                           kTiNoBase);
        if (!valid) {
            throw DataError(std::string("TI ") + what + " table is invalid");
        }
    }
}

}  // namespace

TiTables::TiTables(std::span<std::uint8_t> image,
                   const Architecture& architecture, bool verify_checksum) {
    if constexpr (std::endian::native != std::endian::little) {
        throw DataError("TI tables require a little-endian host");
    }
    metadata_ = parse_ti_header(image);
    if (metadata_.grid_width != Architecture::kGridWidth ||
        metadata_.grid_height != Architecture::kGridHeight ||
        metadata_.port_count != architecture.port_count() ||
        metadata_.port_count >= kNoIndex ||
        metadata_.wire_count != architecture.net_count() ||
        metadata_.group_count != kTiGroupCount ||
        metadata_.lane_slots != kTiLaneSlots ||
        metadata_.near_radius != static_cast<std::uint32_t>(kTiNearRadius) ||
        metadata_.plane_count == 0 || metadata_.plane_count >= kTiNoBase ||
        metadata_.offset_count == 0 || metadata_.offset_count >= kTiNoBase ||
        metadata_.source_count == 0 ||
        metadata_.source_count >= metadata_.port_count ||
        !ti_axes_valid(metadata_) || metadata_.distance_bins == 0 ||
        metadata_.distance_bins > 64U || metadata_.cell_count == 0 ||
        metadata_.cell_count >= kTiNoCell || metadata_.block_count > 32U) {
        throw DataError("TI table dimensions do not match the architecture");
    }
    if (metadata_.architecture_fingerprint != architecture.fingerprint()) {
        throw DataError(
            "architecture fingerprint differs from TI tables; rebuild the "
            "solver");
    }
    layout_ = ti_layout(metadata_);
    if (metadata_.payload_bytes != image.size() - kTiHeaderBytes ||
        layout_.total != metadata_.payload_bytes) {
        throw DataError("TI table payload size is invalid");
    }
    const std::span<std::uint8_t> payload = image.subspan(kTiHeaderBytes);
    if (verify_checksum &&
        lookahead_checksum(payload) != metadata_.payload_checksum) {
        throw DataError("TI table payload checksum failed");
    }
    if (reinterpret_cast<std::uintptr_t>(payload.data()) %
            alignof(std::uint16_t) !=
        0) {
        throw DataError("TI table payload is not uint16 aligned");
    }
    const auto values16 = [&payload](std::size_t offset) {
        return reinterpret_cast<std::uint16_t*>(payload.data() + offset);
    };

    // 平面表 / 偏移表的描述与 From 端口表：属主必须以轮换 0 引用自己的表。
    const std::size_t port_count = architecture.port_count();
    const std::span<const std::uint16_t> plane_tables(
        values16(layout_.plane_tables),
        std::size_t{metadata_.plane_count} * kTiTableFields);
    const std::span<const std::uint16_t> offset_tables(
        values16(layout_.offset_tables),
        std::size_t{metadata_.offset_count} * kTiTableFields);
    check_tables(plane_tables, metadata_.plane_count, port_count, "plane");
    check_tables(offset_tables, metadata_.offset_count, port_count, "offset");
    const std::uint16_t* const sources = values16(layout_.sources);
    from_index_.assign(port_count, kNoIndex);
    for (std::size_t index = 0; index < metadata_.source_count; ++index) {
        const std::uint16_t* const fields = sources + index * kTiSourceFields;
        if (fields[0] >= port_count || from_index_[fields[0]] != kNoIndex ||
            fields[1] >= metadata_.plane_count || fields[2] >= kTiGroupCount ||
            fields[3] >= metadata_.offset_count || fields[4] >= kTiGroupCount) {
            throw DataError("TI From port table is invalid");
        }
        from_index_[fields[0]] = static_cast<std::uint16_t>(index);
    }
    const auto owned = [&](std::span<const std::uint16_t> tables,
                           std::size_t count, std::size_t table_field) {
        for (std::size_t table = 0; table < count; ++table) {
            const std::uint16_t owner = tables[table * kTiTableFields];
            const std::uint16_t source = from_index_[owner];
            if (source == kNoIndex ||
                sources[source * kTiSourceFields + table_field] != table ||
                sources[source * kTiSourceFields + table_field + 1U] != 0U) {
                return false;
            }
        }
        return true;
    };
    if (!owned(plane_tables, metadata_.plane_count, 1U) ||
        !owned(offset_tables, metadata_.offset_count, 3U)) {
        throw DataError("TI table owner does not use its table");
    }

    const std::uint16_t* const slots = values16(layout_.wire_slot);
    std::vector<bool> used(kTiSlots, false);
    for (std::size_t wire = 0; wire < metadata_.wire_count; ++wire) {
        if (slots[wire] >= kTiSlots || used[slots[wire]]) {
            throw DataError("TI wire slot is invalid");
        }
        used[slots[wire]] = true;
    }
    const std::uint16_t* const bins = values16(layout_.distance_bin);
    distance_bin_.assign(bins, bins + ti_distance_span(metadata_));
    for (const std::uint16_t bin : distance_bin_) {
        if (bin >= metadata_.distance_bins) {
            throw DataError("TI distance bin is out of range");
        }
    }
    cell_map_ = ti_cell_map(metadata_, distance_bin_);
    if (static_cast<std::size_t>(std::count_if(
            cell_map_.begin(), cell_map_.end(), [](std::uint16_t cell) {
                return cell != kTiNoCell;
            })) != metadata_.cell_count) {
        throw DataError("TI far-field cell count is invalid");
    }
    // ti_raw_cell = ((象限 * XV + x 码) * YV + y 码) * B + 距离段，象限 =
    // [dx < 0] + 2 [dy < 0]：展开成 x、y 两部分之和再加距离段。
    {
        const std::size_t x_values = ti_x_values(metadata_);
        const std::size_t y_values = ti_y_values(metadata_);
        const std::size_t bins = metadata_.distance_bins;
        const int max_x = static_cast<int>(metadata_.grid_width) - 1;
        const int max_y = static_cast<int>(metadata_.grid_height) - 1;
        cell_x_.resize(static_cast<std::size_t>(2 * max_x + 1));
        for (int dx = -max_x; dx <= max_x; ++dx) {
            const std::size_t code =
                ti_x_code(metadata_, static_cast<std::size_t>(std::abs(dx)));
            cell_x_[static_cast<std::size_t>(dx + max_x)] =
                static_cast<std::uint32_t>(
                    ((dx < 0 ? 1U : 0U) * x_values + code) * y_values * bins);
        }
        cell_y_.resize(static_cast<std::size_t>(2 * max_y + 1));
        for (int dy = -max_y; dy <= max_y; ++dy) {
            const std::size_t code =
                ti_y_code(metadata_, static_cast<std::size_t>(std::abs(dy)));
            cell_y_[static_cast<std::size_t>(dy + max_y)] =
                static_cast<std::uint32_t>(
                    ((dy < 0 ? 2U : 0U) * x_values * y_values + code) * bins);
        }
    }

    // 每个端口的到达 lane（至多 2 个）与代价向量；空槽、非到达线为
    // kTiMissing。到达线落在 3 个以上 lane 的端口不作为 TI To 端口。
    const std::uint16_t* const arrivals = values16(layout_.arrivals);
    to_index_.assign(port_count, kNoIndex);
    targets_.resize(port_count);
    for (std::size_t port = 0; port < port_count; ++port) {
        const std::uint16_t* const costs = arrivals + port * kTiSlots;
        std::size_t lanes[kTiGroupCount];
        std::size_t lane_count = 0;
        for (std::size_t lane = 0; lane < kTiGroupCount; ++lane) {
            bool any = false;
            for (std::size_t slot = 0; slot < kTiLaneSlots; ++slot) {
                const std::size_t index = lane * kTiLaneSlots + slot;
                if (costs[index] != kTiMissing && !used[index]) {
                    throw DataError("TI arrival cost on an empty slot");
                }
                any = any || costs[index] != kTiMissing;
            }
            if (any) {
                lanes[lane_count++] = lane;
            }
        }
        if (lane_count == 0 || lane_count > 2) {
            continue;
        }
        TiTarget& target = targets_[port];
        for (std::size_t k = 0; k < 2; ++k) {
            const std::size_t lane = lanes[std::min(k, lane_count - 1U)];
            target.lane[k] = static_cast<std::uint8_t>(lane);
            target.lane_slot[k] =
                static_cast<std::uint8_t>(lane * kTiLaneSlots);
            for (std::size_t slot = 0; slot < kTiLaneSlots; ++slot) {
                target.cost[k][slot] = k < lane_count
                                           ? costs[lane * kTiLaneSlots + slot]
                                           : kTiMissing;
            }
        }
        to_index_[port] = static_cast<std::uint16_t>(port);
    }

    grid_width_ = static_cast<int>(metadata_.grid_width);
    grid_height_ = static_cast<int>(metadata_.grid_height);
    row_mask_.assign(metadata_.grid_height, 0U);
    column_mask_.assign(metadata_.grid_width, 0U);
    const std::uint16_t* const blocks = values16(layout_.blocks);
    for (std::size_t index = 0; index < metadata_.block_count; ++index) {
        const std::uint16_t* const fields = blocks + index * kTiBlockFields;
        Block block{
            .left = fields[0],
            .right = fields[1],
            .lower = fields[2],
            .upper = fields[3],
            .horizontal_crossable = (fields[4] & kTiBlockHorizontal) != 0U,
            .horizontal_cost = fields[5]};
        if (block.left > block.right || block.right >= grid_width_ ||
            block.lower > block.upper || block.upper >= grid_height_) {
            throw DataError("TI Gap Block is outside the grid");
        }
        const std::uint32_t bit = std::uint32_t{1} << index;
        for (int y = block.lower; y <= block.upper; ++y) {
            row_mask_[static_cast<std::size_t>(y)] |= bit;
        }
        if ((fields[4] & kTiBlockVertical) == 0U) {
            for (int x = block.left; x <= block.right; ++x) {
                column_mask_[static_cast<std::size_t>(x)] |= bit;
            }
        }
        blocks_.push_back(block);
    }

    width_ = layout_.plane_width;
    center_x_ = grid_width_ - 1;
    center_y_ = grid_height_ - 1;

    // TiProber 用的固定布局副本（TiGeometry），其后是 cell_map。
    const std::span<const TotalDelay> vertical =
        architecture.vertical_line_prefix();
    const std::span<const TotalDelay> horizontal =
        architecture.horizontal_line_prefix();
    if (width_ != TiGeometry::kWidth || cell_x_.size() != TiGeometry::kWidth ||
        cell_y_.size() != TiGeometry::kHeight ||
        distance_bin_.size() != TiGeometry::kDistances ||
        row_mask_.size() != Architecture::kGridHeight ||
        column_mask_.size() != Architecture::kGridWidth ||
        vertical.size() < Architecture::kGridWidth ||
        horizontal.size() < Architecture::kGridHeight) {
        throw DataError("TI table geometry does not match the grid");
    }
    geometry_storage_ = std::make_unique<std::byte[]>(
        sizeof(TiGeometry) + cell_map_.size() * sizeof(std::uint16_t));
    auto* const geometry = ::new (geometry_storage_.get()) TiGeometry;
    std::copy(cell_x_.begin(), cell_x_.end(), geometry->cell_x);
    std::copy(cell_y_.begin(), cell_y_.end(), geometry->cell_y);
    std::copy(row_mask_.begin(), row_mask_.end(), geometry->row_mask);
    std::copy(column_mask_.begin(), column_mask_.end(), geometry->column_mask);
    std::copy_n(vertical.begin(), Architecture::kGridWidth,
                geometry->vertical_line);
    std::copy_n(horizontal.begin(), Architecture::kGridHeight,
                geometry->horizontal_line);
    std::copy(distance_bin_.begin(), distance_bin_.end(),
              geometry->distance_bin);
    std::uninitialized_copy(cell_map_.begin(), cell_map_.end(),
                            reinterpret_cast<std::uint16_t*>(geometry + 1));
    geometry_ = geometry;
    std::uint8_t* const offsets = payload.data() + layout_.offsets;
    std::uint16_t* const planes = values16(layout_.planes);
    std::uint16_t* const near = values16(layout_.near);
    decode_offsets(offsets, offset_tables);
    decode_planes(planes, plane_tables);
    decode_near(near, planes);

    sources_.resize(metadata_.source_count);
    for (std::size_t index = 0; index < metadata_.source_count; ++index) {
        const std::uint16_t* const fields = sources + index * kTiSourceFields;
        Source& source = sources_[index];
        source.plane = planes + std::size_t{fields[1]} * layout_.plane_values;
        source.near = near + std::size_t{fields[1]} * layout_.near_values;
        source.plane_rotation = static_cast<std::uint8_t>(fields[2]);
        source.offsets =
            offsets + std::size_t{fields[3]} * layout_.offset_bytes;
        source.offset_rotation = static_cast<std::uint8_t>(fields[4]);
    }
    add_driver_sources(architecture);
}

// 偏移在镜像中按 [slot][cell] 存放；逐表转置为 [cell][slot]（查询时一个
// 单元的 2 个 lane 只占 48 个连续字节）。无基表的表按单元顺序整条记录还原
// 两步差分（预测单元编号更小，已先还原）；有基表的表在基表还原之后逐槽位
// 加上基表轮换后的槽位。
void TiTables::decode_offsets(std::uint8_t* offsets,
                              std::span<const std::uint16_t> tables) {
    const std::size_t cells = metadata_.cell_count;
    const std::size_t bytes = layout_.offset_bytes;
    const TiPredictors predictors = ti_offset_predictors(metadata_, cell_map_);
    std::vector<std::uint8_t> transposed(bytes);
    const auto add_record = [](std::uint8_t* record,
                               const std::uint8_t* base) noexcept {
        for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
            record[slot] = static_cast<std::uint8_t>(record[slot] + base[slot]);
        }
    };
    const auto transpose = [&](const std::uint8_t* block) {
        transpose_offsets(block, transposed.data(), cells);
    };
    for (const bool residual : {false, true}) {
        for (std::size_t table = 0; table < metadata_.offset_count; ++table) {
            const std::uint16_t base = tables[table * kTiTableFields + 1U];
            if ((base != kTiNoBase) != residual) {
                continue;
            }
            std::uint8_t* const block = offsets + table * bytes;
            transpose(block);
            if (!residual) {
                for (std::size_t cell = 0; cell < cells; ++cell) {
                    const std::uint16_t bin = predictors.bin[cell];
                    if (bin != kTiNoCell) {
                        add_record(
                            transposed.data() + cell * kTiSlots,
                            transposed.data() + std::size_t{bin} * kTiSlots);
                    }
                }
                for (std::size_t cell = 0; cell < cells; ++cell) {
                    const std::uint16_t y = predictors.y[cell];
                    if (y != kTiNoCell) {
                        add_record(
                            transposed.data() + cell * kTiSlots,
                            transposed.data() + std::size_t{y} * kTiSlots);
                    }
                }
            } else {
                const std::uint8_t* const source =
                    offsets + std::size_t{base} * bytes;
                const unsigned rotation = tables[table * kTiTableFields + 2U];
                std::array<std::size_t, kTiSlots> from{};
                for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
                    from[slot] = ti_rotated_slot(slot, rotation);
                }
                for (std::size_t cell = 0; cell < cells; ++cell) {
                    std::uint8_t* const record =
                        transposed.data() + cell * kTiSlots;
                    const std::uint8_t* const other = source + cell * kTiSlots;
                    for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
                        record[slot] = static_cast<std::uint8_t>(
                            record[slot] + other[from[slot]]);
                    }
                }
            }
            std::copy(transposed.begin(), transposed.end(), block);
        }
    }
}

namespace {

// 一行平面值的合并与还原：低 / 高字节合成行差分域的 uint16，残差表再加上
// 基表（仍是拆分字节，lane 已轮换），差分行最后加上已还原的参照行。
template <bool kResidual, bool kReference>
void decode_plane_row(std::uint16_t* output, const std::uint8_t* low,
                      const std::uint8_t* high, const std::uint8_t* base_low,
                      const std::uint8_t* base_high,
                      const std::array<std::size_t, kTiGroupCount>& lanes,
                      const std::uint16_t* reference, std::size_t begin,
                      std::size_t count) noexcept {
    for (std::size_t index = begin; index < begin + count;
         index += kTiGroupCount) {
        for (std::size_t lane = 0; lane < kTiGroupCount; ++lane) {
            const std::size_t at = index + lane;
            auto value = static_cast<std::uint32_t>(
                low[at] | (std::uint32_t{high[at]} << 8U));
            if constexpr (kResidual) {
                const std::size_t from = index + lanes[lane];
                value +=
                    base_low[from] | (std::uint32_t{base_high[from]} << 8U);
            }
            if constexpr (kReference) {
                value += reference[at - begin];
            }
            output[at] = static_cast<std::uint16_t>(value);
        }
    }
}

}  // namespace

// 平面在镜像中逐表拆成低 / 高字节两段（残差表存行差分域的残差）。逐表先把
// 拆分字节复制到暂存区，再按从中心向外的行序一遍合并、加基表、还原行差分
// （decode_plane_rows 的顺序），写回原处。残差表先处理：它们的基表此时还是
// 拆分字节，直接读；基表自身没有基表，随后处理。
void TiTables::decode_planes(std::uint16_t* planes,
                             std::span<const std::uint16_t> tables) {
    const std::size_t values = layout_.plane_values;
    const std::size_t row_values = width_ * kTiGroupCount;
    const std::size_t rows = layout_.plane_height;
    const auto center = static_cast<std::size_t>(center_y_);
    constexpr std::size_t kLag = kPlaneRowLag;
    std::vector<std::uint8_t> bytes(values * sizeof(std::uint16_t));
    for (const bool residual : {true, false}) {
        for (std::size_t table = 0; table < metadata_.plane_count; ++table) {
            const std::uint16_t base = tables[table * kTiTableFields + 1U];
            if ((base != kTiNoBase) != residual) {
                continue;
            }
            std::uint16_t* const output = planes + table * values;
            const auto* const stored =
                reinterpret_cast<const std::uint8_t*>(output);
            std::copy(stored, stored + bytes.size(), bytes.begin());
            const std::uint8_t* const low = bytes.data();
            const std::uint8_t* const high = low + values;
            const auto* const base_low =
                residual ? reinterpret_cast<const std::uint8_t*>(
                               planes + std::size_t{base} * values)
                         : nullptr;
            const std::uint8_t* const base_high =
                residual ? base_low + values : nullptr;
            std::array<std::size_t, kTiGroupCount> lanes{};
            for (std::size_t lane = 0; lane < kTiGroupCount; ++lane) {
                lanes[lane] = ti_rotated_lane(
                    lane, residual ? tables[table * kTiTableFields + 2U] : 0U);
            }
            const auto row = [&](std::size_t index, std::size_t reference) {
                const std::size_t begin = index * row_values;
                const std::uint16_t* const source =
                    reference == rows ? nullptr
                                      : output + reference * row_values;
                if (residual) {
                    if (source == nullptr) {
                        decode_plane_row<true, false>(
                            output, low, high, base_low, base_high, lanes,
                            source, begin, row_values);
                    } else {
                        decode_plane_row<true, true>(output, low, high,
                                                     base_low, base_high, lanes,
                                                     source, begin, row_values);
                    }
                } else if (source == nullptr) {
                    decode_plane_row<false, false>(output, low, high, nullptr,
                                                   nullptr, lanes, source,
                                                   begin, row_values);
                } else {
                    decode_plane_row<false, true>(output, low, high, nullptr,
                                                  nullptr, lanes, source, begin,
                                                  row_values);
                }
            };
            // 与中心相距不到 kLag 的行原样存放；其余行参照更靠近中心的行。
            const std::size_t first_raw =
                center >= kLag ? center - kLag + 1U : 0U;
            const std::size_t last_raw = std::min(rows, center + kLag);
            for (std::size_t index = first_raw; index < last_raw; ++index) {
                row(index, rows);
            }
            for (std::size_t index = first_raw; index-- > 0U;) {
                row(index, index + kLag);
            }
            for (std::size_t index = center + kLag; index < rows; ++index) {
                row(index, index - kLag);
            }
        }
    }
}

// 近场在镜像中是相对本表平面值、按 [slot][cell] 拆成低 / 高字节两段；
// 平面解码后逐表原地还原为 [cell][slot] 的绝对值。
void TiTables::decode_near(std::uint16_t* near, const std::uint16_t* planes) {
    std::vector<std::uint16_t> absolute(layout_.near_values);
    for (std::size_t table = 0; table < metadata_.plane_count; ++table) {
        std::uint16_t* const block = near + table * layout_.near_values;
        const auto* const bytes = reinterpret_cast<const std::uint8_t*>(block);
        const std::uint16_t* const plane =
            planes + table * layout_.plane_values;
        for (int dy = -kTiNearRadius; dy <= kTiNearRadius; ++dy) {
            for (int dx = -kTiNearRadius; dx <= kTiNearRadius; ++dx) {
                const std::size_t cell = ti_near_cell(dx, dy);
                const std::uint16_t* const record =
                    plane + position(dx, dy) * kTiGroupCount;
                for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
                    const std::size_t index = slot * kTiNearCells + cell;
                    const auto relative = static_cast<std::uint16_t>(
                        bytes[index] |
                        (bytes[layout_.near_values + index] << 8U));
                    absolute[cell * kTiSlots + slot] =
                        relative == kTiMissing
                            ? kTiMissing
                            : static_cast<std::uint16_t>(
                                  relative + record[slot / kTiLaneSlots]);
                }
            }
        }
        std::copy(absolute.begin(), absolute.end(), block);
    }
}

// 驱动端 Z_w 只经自身 Net 离开（没有 Arc）时，从 Z_w 出发的最短路必经
// Net 到达 I_w，故 T(I_w, D) = T(Z_w, D + δ_w)，δ_w 为 Net 的名义位移。
// 没有自己表的 I_w 借用 Z_w 的表并记下平移（剖面模型对这类端口很差）。
void TiTables::add_driver_sources(const Architecture& architecture) {
    const auto nets = architecture.nets();
    for (const NetTemplate& net : nets) {
        const std::uint16_t driver = from_index_[net.from];
        if (from_index_[net.to] != kNoIndex || driver == kNoIndex ||
            sources_[driver].shift_x != 0 || sources_[driver].shift_y != 0 ||
            !architecture.outgoing_arcs(net.from).empty() ||
            (net.delta_x == 0 && net.delta_y == 0) ||
            sources_.size() >= kNoIndex) {
            continue;
        }
        Source source = sources_[driver];
        source.shift_x = net.delta_x;
        source.shift_y = net.delta_y;
        from_index_[net.to] = static_cast<std::uint16_t>(sources_.size());
        sources_.push_back(source);
    }
}

void TiTables::detour_probes(std::size_t from, std::size_t to, int ax, int ay,
                             int bx, int by, int shift_x, int shift_y,
                             std::uint32_t across, std::uint32_t inside,
                             TiDetours& detours) const noexcept {
    const int dx = bx - ax;
    const int dy = by - ay;
    detours.count = 0;
    // 位移超出虚拟平面的候选不可达，直接略过（与 cost 相同）。
    const auto consider = [&](int x, int y, TotalDelay extra,
                              std::uint8_t kind) {
        if (x < -center_x_ || x > center_x_ || y < -center_y_ ||
            y > center_y_ || detours.count == TiDetours::kMaximum) {
            return;
        }
        detours.probes[detours.count] = probe(from, to, x, y);
        detours.extra[detours.count] = extra;
        detours.kind[detours.count] = kind;
        ++detours.count;
    };
    // 两端在同一 Block 的行范围内且分处两侧：路径只能水平穿越 Block
    // （Block 格不计线长，另加穿越代价），或经 Block 上 / 下第一行空行
    // 折返。折返按总竖直行程查表。
    for (std::uint32_t mask = across; mask != 0U; mask &= mask - 1U) {
        const Block& block =
            blocks_[static_cast<std::size_t>(std::countr_zero(mask))];
        if (std::min(ax, bx) >= block.left || std::max(ax, bx) <= block.right) {
            continue;
        }
        const int step = dx > 0 ? 1 : -1;
        if (block.horizontal_crossable) {
            consider(dx - step * (block.right - block.left + 1) + shift_x,
                     dy + shift_y, block.horizontal_cost, TiDetours::kCrossing);
        }
        if (block.upper + 1 < grid_height_) {
            const int row = block.upper + 1;
            consider(dx + shift_x, (row - ay) + (row - by) + shift_y, 0U,
                     TiDetours::kRowDetour);
        }
        if (block.lower >= 1) {
            const int row = block.lower - 1;
            consider(dx + shift_x, -((ay - row) + (by - row)) + shift_y, 0U,
                     TiDetours::kRowDetour);
        }
        break;
    }
    // 两端在同一竖直不可穿越的 Block 列内、被 Block 竖直隔开：经列左侧或
    // 右侧第一列绕行，按总水平行程查表。
    for (std::uint32_t mask = inside; mask != 0U; mask &= mask - 1U) {
        const Block& block =
            blocks_[static_cast<std::size_t>(std::countr_zero(mask))];
        if (std::min(ay, by) >= block.lower ||
            std::max(ay, by) <= block.upper) {
            continue;
        }
        if (block.left >= 1) {
            const int column = block.left - 1;
            consider(-((ax - column) + (bx - column)) + shift_x, dy + shift_y,
                     0U, TiDetours::kColumnDetour);
        }
        if (block.right + 1 < grid_width_) {
            const int column = block.right + 1;
            consider((column - ax) + (column - bx) + shift_x, dy + shift_y, 0U,
                     TiDetours::kColumnDetour);
        }
        break;
    }
}

}  // namespace vtr_exact
