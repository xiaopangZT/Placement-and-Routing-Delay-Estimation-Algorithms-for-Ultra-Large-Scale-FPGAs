#include "vtr_exact/single_source.hpp"

// 边权是 uint16，环形桶数取 2^16 即可保证待处理距离互不混桶。

#include <algorithm>

namespace vtr_exact {
namespace {

constexpr std::size_t kBucketCount = std::size_t{1} << 16U;

}  // namespace

SingleSourceDijkstra::SingleSourceDijkstra(const Architecture& architecture)
    : architecture_(architecture), buckets_(kBucketCount) {
    while ((std::size_t{1} << port_bits_) < architecture.port_count()) {
        ++port_bits_;
    }
    const std::size_t states = architecture.instance_count() << port_bits_;
    if (states > std::size_t{0xFFFFFFFFU}) {
        throw DataError("architecture is too large for 32-bit search states");
    }
    distance_.assign(states, kUnreachable);
}

void SingleSourceDijkstra::run(Node source) {
    if (source.inst >= architecture_.instance_count() ||
        source.port >= architecture_.port_count()) {
        throw DataError("single-source search start is out of range");
    }
    std::fill(distance_.begin(), distance_.end(), kUnreachable);
    const std::uint32_t port_mask = (1U << port_bits_) - 1U;
    const auto start = static_cast<std::uint32_t>(
        (static_cast<std::size_t>(source.inst) << port_bits_) | source.port);
    distance_[start] = 0;
    buckets_[0].push_back(start);
    std::size_t pending = 1;
    for (TotalDelay current = 0; pending != 0; ++current) {
        auto& bucket = buckets_[current & (kBucketCount - 1U)];
        while (!bucket.empty()) {
            const std::uint32_t state = bucket.back();
            bucket.pop_back();
            --pending;
            if (distance_[state] != current) {
                continue;  // 过期条目
            }
            const Node node{static_cast<InstId>(state >> port_bits_),
                            static_cast<PortId>(state & port_mask)};
            architecture_.for_each_out_edge(node, [&](const GraphEdge& edge) {
                const auto next = static_cast<std::uint32_t>(
                    (static_cast<std::size_t>(edge.to.inst) << port_bits_) |
                    edge.to.port);
                const TotalDelay candidate = current + edge.delay;
                if (candidate < distance_[next]) {
                    distance_[next] = candidate;
                    buckets_[candidate & (kBucketCount - 1U)].push_back(next);
                    ++pending;
                }
            });
        }
    }
}

}  // namespace vtr_exact
