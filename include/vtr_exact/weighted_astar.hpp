#pragma once

// 加权 A*：用 MapLookahead 作启发，在路由图上求最短（或近最短）路径。

#include <vector>

#include "vtr_exact/lookahead.hpp"
#include "vtr_exact/shortest_path.hpp"

namespace vtr_exact {

class WeightedAStar {
public:
    WeightedAStar(const Architecture& architecture,
                  const MapLookahead& lookahead)
        : architecture_(architecture), lookahead_(lookahead) {}

    [[nodiscard]] ShortestPathResult solve(Node from, Node to,
                                           bool reconstruct_path = true);

private:
    void prepare(bool need_links);
    [[nodiscard]] std::vector<Node> reconstruct(NodeIndex source,
                                                NodeIndex target) const;

    const Architecture& architecture_;
    const MapLookahead& lookahead_;
    std::vector<TotalDelay> distance_;
    std::vector<NodeIndex> predecessor_;
    std::vector<NodeIndex> touched_;
};

}  // namespace vtr_exact
