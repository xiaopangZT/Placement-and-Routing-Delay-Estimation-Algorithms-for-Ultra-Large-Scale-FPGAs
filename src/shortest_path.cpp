#include "vtr_exact/shortest_path.hpp"

// 双向 Dijkstra：前向扩出边、后向扩入边，队列下界 >= best 时停止。

#include <algorithm>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

namespace vtr_exact {
namespace {

constexpr TotalDelay kInfinity = std::numeric_limits<TotalDelay>::max();
using QueueEntry = std::pair<TotalDelay, NodeIndex>;
using MinQueue = std::priority_queue<QueueEntry, std::vector<QueueEntry>,
                                     std::greater<QueueEntry>>;

}  // namespace

void BidirectionalDijkstra::Workspace::prepare(std::size_t node_count,
                                               bool need_links) {
    if (distance.size() != node_count) {
        distance.assign(node_count, kInfinity);
        touched.clear();
    } else {
        for (const NodeIndex node : touched) {
            distance[node] = kInfinity;
            if (!link.empty()) {
                link[node] = kInvalidNodeIndex;
            }
        }
        touched.clear();
    }
    if (need_links && link.empty()) {
        link.assign(node_count, kInvalidNodeIndex);
    }
}

void BidirectionalDijkstra::Workspace::set(NodeIndex node,
                                           TotalDelay distance_value) {
    if (distance[node] == kInfinity) {
        touched.push_back(node);
    }
    distance[node] = distance_value;
}

ShortestPathResult BidirectionalDijkstra::solve(Node from, Node to,
                                                bool reconstruct_path) {
    if (!architecture_.has_reverse_graph()) {
        throw DataError(
            "bidirectional Dijkstra requires build_reverse_graph=true");
    }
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

    forward_.prepare(architecture_.node_count(), reconstruct_path);
    backward_.prepare(architecture_.node_count(), reconstruct_path);

    MinQueue forward_queue;
    MinQueue backward_queue;
    forward_.set(source, 0);
    backward_.set(target, 0);
    forward_queue.emplace(0, source);
    backward_queue.emplace(0, target);

    TotalDelay best = kInfinity;
    NodeIndex meeting = kInvalidNodeIndex;

    auto discard_stale = [](MinQueue& queue, const Workspace& workspace) {
        while (!queue.empty() &&
               queue.top().first != workspace.distance[queue.top().second]) {
            queue.pop();
        }
    };
    auto update_best = [&](NodeIndex node) {
        if (forward_.distance[node] == kInfinity ||
            backward_.distance[node] == kInfinity) {
            return;
        }
        const std::uint64_t candidate =
            static_cast<std::uint64_t>(forward_.distance[node]) +
            backward_.distance[node];
        if (candidate < best) {
            best = static_cast<TotalDelay>(candidate);
            meeting = node;
        }
    };

    while (true) {
        discard_stale(forward_queue, forward_);
        discard_stale(backward_queue, backward_);
        if (forward_queue.empty() || backward_queue.empty()) {
            break;
        }
        const std::uint64_t lower_bound =
            static_cast<std::uint64_t>(forward_queue.top().first) +
            backward_queue.top().first;
        // 两边当前最优之和已不小于已知路径，可提前结束。
        if (best != kInfinity && lower_bound >= best) {
            break;
        }

        // 优先扩展当前更短的一侧，保持搜索相对平衡。
        const bool expand_forward =
            forward_queue.top().first <= backward_queue.top().first;
        if (expand_forward) {
            const auto [distance, node] = forward_queue.top();
            forward_queue.pop();
            ++result.settled_forward;
            update_best(node);
            architecture_.for_each_out_edge(
                architecture_.decode_unchecked(node),
                [&](const GraphEdge& edge) {
                    ++result.relaxed_edges;
                    const NodeIndex next =
                        architecture_.encode_unchecked(edge.to);
                    const std::uint64_t candidate =
                        static_cast<std::uint64_t>(distance) + edge.delay;
                    if (candidate >= kInfinity ||
                        candidate >= forward_.distance[next]) {
                        return;
                    }
                    forward_.set(next, static_cast<TotalDelay>(candidate));
                    if (reconstruct_path) {
                        forward_.link[next] = node;
                    }
                    forward_queue.emplace(static_cast<TotalDelay>(candidate),
                                          next);
                    update_best(next);
                });
        } else {
            const auto [distance, node] = backward_queue.top();
            backward_queue.pop();
            ++result.settled_backward;
            update_best(node);
            architecture_.for_each_in_edge(
                architecture_.decode_unchecked(node),
                [&](const IncomingGraphEdge& edge) {
                    ++result.relaxed_edges;
                    const NodeIndex previous =
                        architecture_.encode_unchecked(edge.from);
                    const std::uint64_t candidate =
                        static_cast<std::uint64_t>(distance) + edge.delay;
                    if (candidate >= kInfinity ||
                        candidate >= backward_.distance[previous]) {
                        return;
                    }
                    backward_.set(previous, static_cast<TotalDelay>(candidate));
                    if (reconstruct_path) {
                        // Moving forward in the original graph goes to node.
                        backward_.link[previous] = node;
                    }
                    backward_queue.emplace(static_cast<TotalDelay>(candidate),
                                           previous);
                    update_best(previous);
                });
        }
    }

    if (best != kInfinity) {
        result.distance = best;
        if (reconstruct_path) {
            result.path = reconstruct(source, meeting, target);
        }
    }
    return result;
}

std::vector<Node> BidirectionalDijkstra::reconstruct(NodeIndex source,
                                                     NodeIndex meeting,
                                                     NodeIndex target) const {
    if (meeting == kInvalidNodeIndex) {
        throw DataError("shortest path has no meeting node");
    }
    std::vector<NodeIndex> prefix;
    NodeIndex current = meeting;
    for (std::size_t steps = 0; current != source; ++steps) {
        if (steps >= architecture_.node_count() ||
            current == kInvalidNodeIndex) {
            throw DataError("broken forward predecessor chain");
        }
        prefix.push_back(current);
        current = forward_.link[current];
    }
    prefix.push_back(source);
    std::reverse(prefix.begin(), prefix.end());

    std::vector<Node> path;
    path.reserve(prefix.size() + 16U);
    for (const NodeIndex node : prefix) {
        path.push_back(architecture_.decode_unchecked(node));
    }
    current = meeting;
    for (std::size_t steps = 0; current != target; ++steps) {
        if (steps >= architecture_.node_count()) {
            throw DataError("broken backward successor chain");
        }
        current = backward_.link[current];
        if (current == kInvalidNodeIndex) {
            throw DataError("broken backward successor chain");
        }
        path.push_back(architecture_.decode_unchecked(current));
    }
    return path;
}

}  // namespace vtr_exact
