#pragma once

// 从已加载的 Architecture 生成 router_lookahead.bin 图像（含校准）。

#include <cstdint>
#include <filesystem>
#include <span>
#include <vector>

#include "vtr_exact/architecture.hpp"

namespace vtr_exact {

[[nodiscard]] std::vector<std::uint8_t> build_lookahead_image(
    const Architecture& architecture, const std::filesystem::path& answer_csv,
    bool verbose = false);
// 多个 From,To,delay 文件（公开答案 + 离线精确标签）一起参与校准。
// ti_fallback 为真时剖面模型只作 TI 表的回退：不建短程表、距离校准表全为
// 缺失值（格式不变，压缩后接近 0）。
[[nodiscard]] std::vector<std::uint8_t> build_lookahead_image(
    const Architecture& architecture,
    std::span<const std::filesystem::path> answer_csvs, bool verbose = false,
    bool ti_fallback = false);
[[nodiscard]] std::vector<std::uint8_t> build_lookahead_image(
    const Architecture& architecture, std::span<const std::uint8_t> answer_csv,
    bool verbose = false);

// 同一 SRB 内只经 Arc 的端口间最短延时 [from * port_count + to]；
// 不可达为 kMissingLookahead。
[[nodiscard]] std::vector<std::uint16_t> local_arc_distances(
    const Architecture& architecture);

}  // namespace vtr_exact
