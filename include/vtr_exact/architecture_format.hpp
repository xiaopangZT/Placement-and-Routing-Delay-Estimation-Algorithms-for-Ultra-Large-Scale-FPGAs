#pragma once

// architecture.bin 的二进制布局常量、元数据与小端编解码。
// 文件 = 80 字节头 + 载荷（小端）。载荷含解析后的隐式图，不含 JSON。
// v3：已解析 Net 表按“与名义落点的打包值异或”存储（名义 Net 为 0，压缩后
// 约 1.28 MB → 25 KB），加载时还原。

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace vtr_exact {

inline constexpr std::array<std::uint8_t, 8> kArchitectureMagic = {
    'V', 'T', 'R', 'A', 'R', 'C', 'H', 0};
inline constexpr std::uint32_t kArchitectureVersion = 3;
inline constexpr std::uint32_t kArchitectureHeaderBytes = 80;
inline constexpr std::uint8_t kArchitectureDirectionInput = 1;
inline constexpr std::uint8_t kArchitectureDirectionOutput = 2;

struct ArchitectureMetadata {
    std::uint32_t grid_width{};
    std::uint32_t grid_height{};
    std::uint32_t port_count{};
    std::uint32_t instance_count{};
    std::uint32_t arc_count{};
    std::uint32_t net_count{};
    std::uint32_t valid_net_count{};
    std::uint64_t architecture_fingerprint{};
    std::uint64_t payload_bytes{};
    std::uint64_t payload_checksum{};
};

[[nodiscard]] std::uint64_t architecture_checksum(
    std::span<const std::uint8_t> bytes) noexcept;
void append_architecture_u8(std::vector<std::uint8_t>& output,
                            std::uint8_t value);
void append_architecture_u16(std::vector<std::uint8_t>& output,
                             std::uint16_t value);
void append_architecture_u32(std::vector<std::uint8_t>& output,
                             std::uint32_t value);
void append_architecture_u64(std::vector<std::uint8_t>& output,
                             std::uint64_t value);
void append_architecture_i16(std::vector<std::uint8_t>& output,
                             std::int16_t value);
void append_architecture_u16_array(std::vector<std::uint8_t>& output,
                                   std::span<const std::uint16_t> values);
void append_architecture_u32_array(std::vector<std::uint8_t>& output,
                                   std::span<const std::uint32_t> values);
void append_architecture_string16(std::vector<std::uint8_t>& output,
                                  std::string_view text);

[[nodiscard]] std::vector<std::uint8_t> serialize_architecture_header(
    const ArchitectureMetadata& metadata);
[[nodiscard]] ArchitectureMetadata parse_architecture_header(
    std::span<const std::uint8_t> image);

class ArchitecturePayloadReader {
public:
    explicit ArchitecturePayloadReader(std::span<const std::uint8_t> payload);

    [[nodiscard]] std::uint8_t u8();
    [[nodiscard]] std::uint16_t u16();
    [[nodiscard]] std::uint32_t u32();
    [[nodiscard]] std::int16_t i16();
    [[nodiscard]] std::string string16();
    void u16_array(std::vector<std::uint16_t>& output, std::size_t count);
    void u32_array(std::vector<std::uint32_t>& output, std::size_t count);
    void expect_consumed() const;

private:
    void require(std::size_t bytes) const;

    std::span<const std::uint8_t> payload_;
    std::size_t offset_{};
};

}  // namespace vtr_exact
