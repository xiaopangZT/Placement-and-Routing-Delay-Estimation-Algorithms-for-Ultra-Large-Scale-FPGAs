#pragma once

// 离线工具用的 ti_tables.bin 原始镜像（未压缩，格式 v4）：校验头、布局、
// 表描述与校验和，按表取出各段（镜像中的存储形式，或还原残差与字节拆分
// 之后的值），并提供改写 From 端口的借用来源、偏移的无损规范化、重算
// 校验和、偏移单元差分的编解码与残差计算。只链接进离线工具、TI 构建器与
// 测试，不进入 estimate（运行期加载见 ti_tables.hpp）。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <vector>

#include "vtr_exact/ti_format.hpp"
#include "vtr_exact/types.hpp"

namespace vtr_exact {

// 一个 From 端口：平面表（含近场）与偏移表的序号及各自的 lane 轮换。
struct TiSource {
    PortId port{};
    std::uint16_t plane{};
    std::uint16_t plane_rotation{};
    std::uint16_t offset{};
    std::uint16_t offset_rotation{};
};

// 平面表或偏移表的描述：属主端口、残差基表（kTiNoBase 为无）与基表轮换。
struct TiTable {
    PortId owner{};
    std::uint16_t base{kTiNoBase};
    std::uint16_t rotation{};
};

// TiImage::canonicalize_offsets 的统计。
struct TiCanonicalStats {
    std::size_t targets{};  // 保留为 TI To 端口的端口数
    std::size_t needed{};   // 保留原值的偏移项
    std::size_t entries{};  // 偏移项总数
};

class TiImage {
public:
    // 校验 magic、版本、布局、载荷大小、单元数、From 端口与表描述、校验和；
    // 不合法时抛 DataError。
    explicit TiImage(std::vector<std::uint8_t> bytes);
    [[nodiscard]] static TiImage read(const std::filesystem::path& path);
    // 先写临时文件再改名；写之前调用方应已 update_checksum。
    void write(const std::filesystem::path& path) const;

    [[nodiscard]] const TiMetadata& metadata() const noexcept {
        return metadata_;
    }
    [[nodiscard]] const TiLayout& layout() const noexcept { return layout_; }
    [[nodiscard]] std::span<const std::uint8_t> bytes() const noexcept {
        return bytes_;
    }

    [[nodiscard]] std::size_t plane_count() const noexcept {
        return metadata_.plane_count;
    }
    [[nodiscard]] std::size_t offset_count() const noexcept {
        return metadata_.offset_count;
    }
    [[nodiscard]] std::vector<TiSource> sources() const;
    [[nodiscard]] std::optional<TiSource> source_of(PortId port) const;
    [[nodiscard]] TiTable plane_table(std::size_t table) const;
    [[nodiscard]] TiTable offset_table(std::size_t table) const;
    // 属主为 owner 的表序号。
    [[nodiscard]] std::optional<std::size_t> plane_table_of(PortId owner) const;
    [[nodiscard]] std::optional<std::size_t> offset_table_of(
        PortId owner) const;
    [[nodiscard]] std::vector<std::uint16_t> distance_bins() const;
    [[nodiscard]] std::vector<std::uint16_t> wire_slots() const;

    // 各段按镜像中的存储形式返回：平面为拆成低 / 高字节两段的行差分值
    // （有基表时为残差），近场为相对平面的低字节段 + 高字节段，偏移为
    // [slot][cell]（无基表时为单元差分，有基表时为绝对值残差）。
    [[nodiscard]] std::span<const std::uint8_t> plane_bytes(
        std::size_t table) const;
    [[nodiscard]] std::span<const std::uint8_t> near_bytes(
        std::size_t table) const;
    [[nodiscard]] std::span<const std::uint8_t> offset_bytes(
        std::size_t table) const;
    // 还原后的值：平面为行差分域的 uint16（合并字节、加上基表），偏移为
    // [slot][cell] 的绝对值。
    [[nodiscard]] std::vector<std::uint16_t> plane_values(
        std::size_t table) const;
    [[nodiscard]] std::vector<std::uint8_t> offset_rows(
        std::size_t table) const;

    // 把 source.port 的 From 端口项换成 source（必须引用已有的表），并重算
    // 校验和。属主的项必须仍以轮换 0 引用自己的表。
    void set_source(const TiSource& source);
    // 远场偏移的无损规范化：to_ports 中能作 TI To 端口（到达线落在 1～2
    // 个 lane 上）的端口为目标。对每个读某张偏移表的 From 端口（属主与借用
    // 者，各用自己的平面与轮换）、每个远场位移与每个目标，标记取得 W 模型
    // 最小值（含并列；与运行期相同的饱和加法）的偏移项。其余项改成单元
    // 差分的预测值（存储为 0；残差表等于基表的对应项），预测值小于原值时
    // 改成 255：只调大，所以目标的任何 TI 代价都不变，镜像却更易压缩。
    // 其余端口的到达代价清空，运行期不再作 TI To 端口（走剖面回退）。最后
    // 重算校验和。
    TiCanonicalStats canonicalize_offsets(std::span<const PortId> to_ports,
                                          unsigned threads);
    // 改写载荷后重算头中的校验和。
    void update_checksum();

private:
    [[nodiscard]] std::span<const std::uint8_t> payload() const noexcept {
        return std::span<const std::uint8_t>(bytes_).subspan(kTiHeaderBytes);
    }
    [[nodiscard]] std::uint16_t payload_u16(std::size_t offset) const;
    void store_payload_u16(std::size_t offset, std::uint16_t value);
    [[nodiscard]] TiTable table_at(std::size_t offset) const;
    void check_plane(std::size_t table) const;
    void check_offset(std::size_t table) const;
    void validate_tables() const;

    std::vector<std::uint8_t> bytes_;
    TiMetadata metadata_;
    TiLayout layout_;
};

// 远场偏移的单元差分（ti_format.hpp：先减 y 码小 1 的单元，再减距离段
// 小 1 的单元，模 256）。一行 = 一个槽位在全部稠密单元上的偏移。
class TiOffsetCoder {
public:
    explicit TiOffsetCoder(const TiImage& image);

    [[nodiscard]] std::vector<std::uint8_t> decode(
        std::span<const std::uint8_t> coded) const;
    [[nodiscard]] std::vector<std::uint8_t> encode(
        std::span<const std::uint8_t> absolute) const;
    [[nodiscard]] const TiPredictors& predictors() const noexcept {
        return predictors_;
    }

private:
    TiPredictors predictors_;
};

// 偏移表 table 相对 base（槽位按 rotation 轮换）的残差 [slot][cell]，用来
// 估计残差编码的体积：还原后的绝对值逐单元相减（模 256），coded 为真时
// 再做单元差分。
[[nodiscard]] std::vector<std::uint8_t> ti_offset_residual(const TiImage& image,
                                                           std::size_t table,
                                                           std::size_t base,
                                                           unsigned rotation,
                                                           bool coded);
// 平面表 table 相对 base（lane 按 rotation 轮换）的残差：行差分域逐值相减
// （模 65536），按小端 uint16 字节返回。
[[nodiscard]] std::vector<std::uint8_t> ti_plane_residual(const TiImage& image,
                                                          std::size_t table,
                                                          std::size_t base,
                                                          unsigned rotation);

// uint16 序列的小端字节。
[[nodiscard]] std::vector<std::uint8_t> u16_bytes(
    std::span<const std::uint16_t> values);
// 小端 uint16 序列的高低字节拆分：全部低字节在前、高字节在后。
[[nodiscard]] std::vector<std::uint8_t> split_u16_bytes(
    std::span<const std::uint8_t> values);

}  // namespace vtr_exact
