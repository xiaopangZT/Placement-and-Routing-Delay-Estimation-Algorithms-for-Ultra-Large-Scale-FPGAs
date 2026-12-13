#pragma once

// 离线生成 ti_tables.bin：每个 From 端口在虚拟网格上做（线型，位移）
// 状态的精确 Dial Dijkstra，按到达 lane 合成交错平面，近场逐线保存精确
// 代价，远场按单元拟合每条线相对其 lane 平面的偏移（见 ti_format.hpp）；
// 公开答案之外的同类端口按 TiExtraMode 建混合表、完整表或别名。A/B 双胞胎
// 的表存成残差。各端口独立，输出与线程数无关。

#include <cstdint>
#include <span>
#include <vector>

#include "vtr_exact/architecture.hpp"

namespace vtr_exact {

// 远场单元划分（ti_format.hpp）：|dx| < exact_x、|dy| < exact_y 各自成
// 单元，更远处按最长水平 / 竖直线跨度取模；distance_limits 为距离段
// （Chebyshev 距离）的上界，最后一段到无穷远。网格只有 120 列，小 |dx|
// 的偏移取决于确切的 |dx|，按跨度取模会把 |dx| = 3 与 13 混在一起；中距离
// 的竖直方向同理。偏移规范化后体积不再紧张，默认的 |dy| < 24 比 |dy| < 12
// 在 VAL-C 上高 0.039（帧 +6.7 MB，估计每行 +0.4 ns）；再加距离段 24/32/48
// 共 +0.049，但帧 +17.4 MB、每行 +1.7 ns，不划算。
struct TiCellOptions {
    std::uint32_t exact_x = 21;
    std::uint32_t exact_y = 24;
    std::vector<std::uint32_t> distance_limits = {16, 64, 128};
    // 带分界（格式 v4，各至多 kTiMaxBands 个，递增且大于 exact）：
    // |dx| >= exact_x 时余数相同、所在带不同的位移各自成单元。
    std::vector<std::uint32_t> x_bands = {31, 61};
    std::vector<std::uint32_t> y_bands = {};
};

// 公开答案之外的同类端口（extra）怎样建表：
//   kHybrid：自己的平面与近场；有公开双胞胎时偏移也自己拟合（对双胞胎存
//     残差），否则借用同类端口的偏移并轮换（按自己的平面挑选来源）；
//   kOwn：全部自己建表（提交版；偏移经 TiImage::canonicalize_offsets 规范化
//     后才放得进 100 MB，不规范化时约超出 20 MB）；
//   kAlias：平面与偏移都借用同类端口的表（v2 的别名）。
enum class TiExtraMode { kHybrid, kOwn, kAlias };

struct TiBuildOptions {
    unsigned threads = 1;
    bool verbose = false;
    TiCellOptions cells;
    TiExtraMode extra = TiExtraMode::kHybrid;
    // kHybrid：再给自己拟合偏移后 TI 部分得分提高最多的这么多个混合端口
    // 建偏移表（按构建时的精确代价评估，不看验证集）。
    std::size_t extra_full = 0;
};

// architecture 必须从 JSON 加载（需要 Gap Block 描述）。from_ports 各建完整
// 的表；extra_ports 中与某个 From 端口同一拓扑类别的端口按 options.extra
// 处理；to_weight[port] 为挑选借用来源时 To 端口的权重（公开答案中的出现
// 次数）。
[[nodiscard]] std::vector<std::uint8_t> build_ti_image(
    const Architecture& architecture, std::span<const PortId> from_ports,
    std::span<const PortId> extra_ports, std::span<const double> to_weight,
    const TiBuildOptions& options);

}  // namespace vtr_exact
