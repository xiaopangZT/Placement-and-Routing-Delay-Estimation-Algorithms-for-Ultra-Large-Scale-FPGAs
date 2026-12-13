#pragma once

// 单源全图精确最短路（Dial 桶队列）：离线生成精确标签用，不进入 estimate。
// 节点按 inst * 2^k + port 编号（2^k >= 端口数），解码只需移位；同一 SRB
// 的端口连续存放，Arc 松弛基本落在同一小块内存里。

#include <cstddef>
#include <cstdint>
#include <vector>

#include "vtr_exact/architecture.hpp"

namespace vtr_exact {

class SingleSourceDijkstra {
public:
    explicit SingleSourceDijkstra(const Architecture& architecture);

    // 计算 source 到所有节点的最短延时。
    void run(Node source);
    // 不可达返回 kUnreachable；须先 run。
    [[nodiscard]] TotalDelay distance(Node target) const noexcept {
        return distance_[(static_cast<std::size_t>(target.inst) << port_bits_) |
                         target.port];
    }

    static constexpr TotalDelay kUnreachable = 0xFFFFFFFFU;

private:
    const Architecture& architecture_;
    unsigned port_bits_{};
    std::vector<TotalDelay> distance_;
    std::vector<std::vector<std::uint32_t>> buckets_;  // 环形，距离 mod 2^16
};

}  // namespace vtr_exact
