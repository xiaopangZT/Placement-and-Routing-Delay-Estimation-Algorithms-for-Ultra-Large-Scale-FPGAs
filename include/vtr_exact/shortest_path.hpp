#pragma once

// 双向 Dijkstra：在完整路由图上求最短延时（及可选路径），用于校验/对照。

#include <cstddef>
#include <optional>
#include <vector>

#include "vtr_exact/architecture.hpp"

namespace vtr_exact {

struct ShortestPathResult {
    std::optional<TotalDelay> distance;  // 无路径则为 nullopt
    std::vector<Node> path;
    std::size_t settled_forward{};
    std::size_t settled_backward{};
    std::size_t relaxed_edges{};
};

class BidirectionalDijkstra {
public:
    explicit BidirectionalDijkstra(const Architecture& architecture)
        : architecture_(architecture) {}

    // 需要 Architecture 以 build_reverse_graph=true 加载。
    [[nodiscard]] ShortestPathResult solve(Node from, Node to,
                                           bool reconstruct_path = true);

private:
    // 复用缓冲：只清空上次触及的节点，避免整表 memset。
    struct Workspace {
        std::vector<TotalDelay> distance;
        std::vector<NodeIndex> link;
        std::vector<NodeIndex> touched;

        void prepare(std::size_t node_count, bool need_links);
        void set(NodeIndex node, TotalDelay distance_value);
    };

    [[nodiscard]] std::vector<Node> reconstruct(NodeIndex source,
                                                NodeIndex meeting,
                                                NodeIndex target) const;

    const Architecture& architecture_;
    Workspace forward_;
    Workspace backward_;
};

}  // namespace vtr_exact
