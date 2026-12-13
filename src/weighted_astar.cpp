#include "vtr_exact/weighted_astar.hpp"

// 加权 A*：优先键 = 5*g + 6*h（与 MapLookahead::estimate 的 5/6 配套）。

#include <algorithm>
#include <limits>
#include <queue>
#include <tuple>

namespace vtr_exact {
namespace {

constexpr TotalDelay kInfinity = std::numeric_limits<TotalDelay>::max();

struct QueueEntry {
    std::uint64_t key{};
    TotalDelay distance{};
    NodeIndex node{};

    friend bool operator>(const QueueEntry& left, const QueueEntry& right) {
        return std::tie(left.key, left.distance, left.node) >
               std::tie(right.key, right.distance, right.node);
    }
};

[[nodiscard]] std::uint64_t weighted_key(TotalDelay distance,
                                         TotalDelay estimate) {
    // 等价于比较 distance + (6/5)*estimate，避免浮点。
    return static_cast<std::uint64_t>(distance) * 5U +
           static_cast<std::uint64_t>(estimate) * 6U;
}

}  // namespace

void WeightedAStar::prepare(bool need_links) {
    if (distance_.size() != architecture_.node_count()) {
        distance_.assign(architecture_.node_count(), kInfinity);
        touched_.clear();
    } else {
        for (const NodeIndex node : touched_) {
            distance_[node] = kInfinity;
            if (!predecessor_.empty()) {
                predecessor_[node] = kInvalidNodeIndex;
            }
        }
        touched_.clear();
    }
    if (need_links && predecessor_.empty()) {
        predecessor_.assign(architecture_.node_count(), kInvalidNodeIndex);
    }
}

ShortestPathResult WeightedAStar::solve(Node from, Node to,
                                        bool reconstruct_path) {
    prepare(reconstruct_path);
    const NodeIndex source = architecture_.encode_unchecked(from);
    const NodeIndex target = architecture_.encode_unchecked(to);
    ShortestPathResult result;
    if (source == target) {
        result.distance = 0;
        if (reconstruct_path) {
            result.path.push_back(from);
        }
        return result;
    }

    std::priority_queue<QueueEntry, std::vector<QueueEntry>,
                        std::greater<QueueEntry>>
        queue;
    distance_[source] = 0;
    touched_.push_back(source);
    queue.push({weighted_key(0, lookahead_.estimate(architecture_, from, to)),
                0, source});
    while (!queue.empty()) {
        const QueueEntry current = queue.top();
        queue.pop();
        if (current.distance != distance_[current.node]) {
            continue;
        }
        ++result.settled_forward;
        if (current.node == target) {
            result.distance = current.distance;
            if (reconstruct_path) {
                result.path = reconstruct(source, target);
            }
            return result;
        }
        architecture_.for_each_out_edge(
            architecture_.decode_unchecked(current.node),
            [&](const GraphEdge& edge) {
                ++result.relaxed_edges;
                const NodeIndex next = architecture_.encode_unchecked(edge.to);
                const std::uint64_t candidate =
                    static_cast<std::uint64_t>(current.distance) + edge.delay;
                if (candidate >= kInfinity || candidate >= distance_[next]) {
                    return;
                }
                if (distance_[next] == kInfinity) {
                    touched_.push_back(next);
                }
                distance_[next] = static_cast<TotalDelay>(candidate);
                if (reconstruct_path) {
                    predecessor_[next] = current.node;
                }
                const TotalDelay estimate =
                    lookahead_.estimate(architecture_, edge.to, to);
                queue.push(
                    {weighted_key(static_cast<TotalDelay>(candidate), estimate),
                     static_cast<TotalDelay>(candidate), next});
            });
    }
    return result;
}

std::vector<Node> WeightedAStar::reconstruct(NodeIndex source,
                                             NodeIndex target) const {
    std::vector<Node> reverse_path;
    NodeIndex current = target;
    for (std::size_t steps = 0;; ++steps) {
        if (steps >= architecture_.node_count() ||
            current == kInvalidNodeIndex) {
            throw DataError("broken A* predecessor chain");
        }
        reverse_path.push_back(architecture_.decode_unchecked(current));
        if (current == source) {
            break;
        }
        current = predecessor_[current];
    }
    std::reverse(reverse_path.begin(), reverse_path.end());
    return reverse_path;
}

}  // namespace vtr_exact
