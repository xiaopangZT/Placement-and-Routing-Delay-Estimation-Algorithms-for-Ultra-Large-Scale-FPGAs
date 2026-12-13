#pragma once

// 基础类型与图上的公共数据结构：节点、边、延时单位。

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

namespace vtr_exact {

using PortId = std::uint16_t;      // 端口在 SRB_Port 中的下标
using InstId = std::uint16_t;      // 实例（tile）在 SRB_Inst 中的下标
using EdgeDelay = std::uint16_t;   // 单条边延时
using TotalDelay = std::uint32_t;  // 路径累计延时
using NodeIndex = std::uint32_t;  // 扁平节点编号：inst * port_count + port

inline constexpr PortId kInvalidPortId = std::numeric_limits<PortId>::max();
inline constexpr InstId kInvalidInstId = std::numeric_limits<InstId>::max();
inline constexpr NodeIndex kInvalidNodeIndex =
    std::numeric_limits<NodeIndex>::max();

// 架构/CSV/嵌入数据不合法时抛出（区别于用法错误的 invalid_argument）。
class DataError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

// 图节点 = 某个实例上的某个端口（对应 pin 名如 SRB_x_y/PortName）。
struct Node {
    InstId inst{kInvalidInstId};
    PortId port{kInvalidPortId};

    friend bool operator==(const Node&, const Node&) = default;
};

// 一条请求的两端：坐标 + 端口。批量估计的热路径直接用坐标，InstId 只在
// 少见分支里按坐标现查（Architecture::instance_at）。
struct RequestEndpoints {
    std::uint16_t from_x{};
    std::uint16_t from_y{};
    std::uint16_t to_x{};
    std::uint16_t to_y{};
    PortId from_port{kInvalidPortId};
    PortId to_port{kInvalidPortId};
};

// 一个桶的行（解析时按输入顺序追加）：data[0, size) 有效。容量只增不减，
// 块之间复用（clear 只清零行数）。解析热循环按 data / size / capacity 直接
// 写入记录（不经栈上的临时对象），容量用完时调用 grow。
struct RequestBucket {
    static constexpr std::uint32_t kInitialCapacity = 1024;

    std::unique_ptr<RequestEndpoints[]> data;
    std::uint32_t size{};
    std::uint32_t capacity{};

    [[nodiscard]] std::span<const RequestEndpoints> rows() const noexcept {
        return {data.get(), size};
    }
    void clear() noexcept { size = 0; }
    void push_back(const RequestEndpoints& request) {
        if (size == capacity) {
            grow();
        }
        data[size++] = request;
    }
    // 容量翻倍（至少 kInitialCapacity），保留已有行。
    [[gnu::noinline]] void grow() {
        if (capacity > std::numeric_limits<std::uint32_t>::max() / 2U) {
            throw std::length_error("request bucket is too large");
        }
        const std::uint32_t grown = std::max(kInitialCapacity, capacity * 2U);
        auto storage = std::make_unique<RequestEndpoints[]>(grown);
        std::copy_n(data.get(), size, storage.get());
        data = std::move(storage);
        capacity = grown;
    }
};

// 请求按 From 端口分桶（批量估计的桶）：解析时直接写进各桶。行的桶为
// to_covered[To 端口] 不为 0 时的 from_bucket[From 端口]；To 端口是到达
// 端口（arrival_offset 不为 0 且 to_arrival[To 端口] 不为 0）时为
// from_bucket[From 端口] + arrival_offset（同一 From 的到达子桶）；否则
// fallback（普通桶的最后一个，逐行估计）。from_bucket 中没有表的端口已是
// fallback，它的到达子桶（最后一个桶）也逐行估计。
struct RequestBucketMap {
    std::vector<std::uint16_t> from_bucket;  // [port]
    std::vector<std::uint8_t> to_covered;    // [port]
    std::vector<std::uint8_t> to_arrival;  // [port]；arrival_offset 为 0 时可空
    std::uint16_t fallback{};
    // 到达子桶相对普通桶的偏移（fallback + 1）；没有到达子桶时为 0。
    std::uint16_t arrival_offset{};

    [[nodiscard]] std::size_t bucket_count() const noexcept {
        return std::size_t{fallback} + 1U + arrival_offset;
    }
    [[nodiscard]] std::uint16_t bucket(PortId from, PortId to) const noexcept {
        if (to_covered[to] != 0U) {
            return from_bucket[from];
        }
        return arrival_offset != 0U && to_arrival[to] != 0U
                   ? static_cast<std::uint16_t>(from_bucket[from] +
                                                arrival_offset)
                   : fallback;
    }
};

enum class EdgeKind : std::uint8_t { kArc, kNet };

struct GraphEdge {
    Node to;
    EdgeDelay delay{};
    EdgeKind kind{EdgeKind::kArc};
};

struct IncomingGraphEdge {
    Node from;
    EdgeDelay delay{};
    EdgeKind kind{EdgeKind::kArc};
};

}  // namespace vtr_exact
