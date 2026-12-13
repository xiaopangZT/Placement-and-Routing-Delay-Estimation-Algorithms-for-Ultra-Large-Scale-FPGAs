// 离线工具：用单源全图精确最短路生成 From,To,delay 标签（答案 CSV 格式）。
//
// 端口集合由公开答案推出：观测到的 From/To 端口，再按拓扑类别
// （calibration_classes，与端口名无关）扩展到同类端口。源点实例、
// 目标实例都在网格上均匀采样。public 模式只用观测到的端口，并按它们
// 在公开答案中的出现频率加权（与官方请求的端口分布一致，用作主验证集）。
// 每个源点的随机数只由 (seed, 源点序号) 决定，输出与线程数、调度顺序无关。

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <random>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/calibration.hpp"
#include "vtr_exact/csv.hpp"
#include "vtr_exact/single_source.hpp"

namespace {

using vtr_exact::Architecture;
using vtr_exact::Node;
using vtr_exact::PortId;
using vtr_exact::TotalDelay;

struct Label {
    Node to;
    TotalDelay delay{};
};

struct PortSets {
    std::vector<PortId> observed_from;
    std::vector<PortId> candidate_from;
    std::vector<PortId> candidate_to;
    std::vector<std::uint64_t> from_count;  // [port] 公开答案中作 From 的行数
    std::vector<std::uint64_t> to_count;
};

// 端口抽样：权重为空时均匀，否则按累计权重二分。
struct PortSampler {
    std::vector<PortId> ports;
    std::vector<std::uint64_t> cumulative;

    [[nodiscard]] PortId pick(std::mt19937_64& random) const {
        if (cumulative.empty()) {
            return ports[random() % ports.size()];
        }
        const std::uint64_t ticket = random() % cumulative.back();
        const auto found =
            std::upper_bound(cumulative.begin(), cumulative.end(), ticket);
        return ports[static_cast<std::size_t>(found - cumulative.begin())];
    }
};

[[nodiscard]] PortSampler weighted_sampler(
    const std::vector<std::uint64_t>& counts) {
    PortSampler sampler;
    std::uint64_t total = 0;
    for (std::size_t port = 0; port < counts.size(); ++port) {
        if (counts[port] == 0) {
            continue;
        }
        total += counts[port];
        sampler.ports.push_back(static_cast<PortId>(port));
        sampler.cumulative.push_back(total);
    }
    return sampler;
}

[[nodiscard]] std::vector<std::uint8_t> read_file(
    const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input || input.tellg() < 0) {
        throw vtr_exact::DataError(path.string() + ": cannot read file");
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(input.tellg()));
    input.seekg(0);
    if (!input.read(reinterpret_cast<char*>(bytes.data()),
                    static_cast<std::streamsize>(bytes.size()))) {
        throw vtr_exact::DataError(path.string() + ": cannot read file");
    }
    return bytes;
}

[[nodiscard]] bool has_out_edge(const Architecture& architecture, PortId port) {
    return !architecture.outgoing_arcs(port).empty() ||
           architecture.net_index(port).has_value();
}

[[nodiscard]] PortSets port_sets(const Architecture& architecture,
                                 const std::filesystem::path& answers) {
    std::set<PortId> from;
    std::set<PortId> to;
    PortSets result;
    result.from_count.assign(architecture.port_count(), 0);
    result.to_count.assign(architecture.port_count(), 0);
    vtr_exact::QueryCsvReader reader(answers, architecture);
    vtr_exact::QueryRecord record;
    while (reader.next(record)) {
        from.insert(record.from.port);
        to.insert(record.to.port);
        ++result.from_count[record.from.port];
        ++result.to_count[record.to.port];
    }
    const vtr_exact::CalibrationClasses classes =
        vtr_exact::calibration_classes(architecture);
    std::set<std::uint32_t> from_classes;
    std::set<std::uint32_t> to_classes;
    for (const PortId port : from) {
        from_classes.insert(classes.ports[port]);
    }
    for (const PortId port : to) {
        to_classes.insert(classes.ports[port]);
    }
    result.observed_from.assign(from.begin(), from.end());
    for (std::size_t index = 0; index < architecture.port_count(); ++index) {
        const auto port = static_cast<PortId>(index);
        if (from_classes.contains(classes.ports[port]) &&
            has_out_edge(architecture, port)) {
            result.candidate_from.push_back(port);
        }
        if (to_classes.contains(classes.ports[port])) {
            result.candidate_to.push_back(port);
        }
    }
    return result;
}

[[nodiscard]] PortSampler from_sampler(const PortSets& sets,
                                       std::string_view mode) {
    if (mode == "observed") {
        return {sets.observed_from, {}};
    }
    if (mode == "candidates") {
        return {sets.candidate_from, {}};
    }
    if (mode == "unseen") {
        PortSampler result;
        std::set_difference(
            sets.candidate_from.begin(), sets.candidate_from.end(),
            sets.observed_from.begin(), sets.observed_from.end(),
            std::back_inserter(result.ports));
        return result;
    }
    if (mode == "public") {
        return weighted_sampler(sets.from_count);
    }
    throw std::invalid_argument(
        "from-mode must be observed, unseen, candidates, or public");
}

[[nodiscard]] std::uint64_t mix_seed(std::uint64_t seed, std::uint64_t index) {
    std::uint64_t value = seed + 0x9E3779B97F4A7C15ULL * (index + 1U);
    value = (value ^ (value >> 30U)) * 0xBF58476D1CE4E5B9ULL;
    value = (value ^ (value >> 27U)) * 0x94D049BB133111EBULL;
    return value ^ (value >> 31U);
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc != 8 && argc != 9) {
            throw std::invalid_argument(
                "usage: vtr_exact_label_gen <arch-dir|architecture.bin> "
                "<public-answers.csv> <output.csv> "
                "<observed|unseen|candidates|public> <sources> "
                "<targets-per-source> <seed> [threads]");
        }
        // 架构可来自 JSON 目录或 architecture.bin；构建期用 JSON 目录，
        // 使标签只依赖架构源文件而不依赖生成的镜像。
        const std::filesystem::path architecture_path = argv[1];
        const Architecture architecture = [&] {
            if (std::filesystem::is_directory(architecture_path)) {
                return Architecture::load(architecture_path,
                                          {.build_reverse_graph = false});
            }
            const std::vector<std::uint8_t> image =
                read_file(architecture_path);
            return Architecture::load(std::span<const std::uint8_t>(image),
                                      {.build_reverse_graph = false});
        }();
        const PortSets sets = port_sets(architecture, argv[2]);
        const std::string_view mode = argv[4];
        const PortSampler source_ports = from_sampler(sets, mode);
        // public 模式的目标端口按公开答案频率加权；其余模式在同类扩展
        // 后的候选目标端口中均匀抽取。
        const PortSampler target_ports =
            mode == "public" ? weighted_sampler(sets.to_count)
                             : PortSampler{sets.candidate_to, {}};
        const std::size_t source_count = std::stoul(argv[5]);
        const std::size_t targets_per_source = std::stoul(argv[6]);
        const std::uint64_t seed = std::stoull(argv[7]);
        const unsigned threads =
            argc == 9
                ? static_cast<unsigned>(std::stoul(argv[8]))
                : std::max(1U,
                           std::min(8U, std::thread::hardware_concurrency()));
        if (source_ports.ports.empty() || target_ports.ports.empty()) {
            throw vtr_exact::DataError("no candidate endpoint ports");
        }
        std::cerr << "label_gen: from ports=" << source_ports.ports.size()
                  << " (observed " << sets.observed_from.size()
                  << ", candidates " << sets.candidate_from.size()
                  << "), to ports=" << target_ports.ports.size() << '\n';

        std::vector<Node> sources(source_count);
        for (std::size_t index = 0; index < source_count; ++index) {
            std::mt19937_64 random(mix_seed(seed, index));
            const auto inst = static_cast<vtr_exact::InstId>(
                random() % architecture.instance_count());
            sources[index] = {inst, source_ports.pick(random)};
        }

        std::vector<std::vector<Label>> labels(source_count);
        std::atomic<std::size_t> next{0};
        std::atomic<std::size_t> done{0};
        std::mutex error_mutex;
        std::exception_ptr error;
        const auto worker = [&] {
            try {
                vtr_exact::SingleSourceDijkstra search(architecture);
                for (std::size_t index = next++; index < source_count;
                     index = next++) {
                    search.run(sources[index]);
                    std::mt19937_64 random(
                        mix_seed(seed ^ 0x5DEECE66DULL, index));
                    std::vector<Label>& output = labels[index];
                    output.reserve(targets_per_source);
                    // 不可达目标重抽，最多尝试 4 倍次数。
                    for (std::size_t attempt = 0;
                         output.size() < targets_per_source &&
                         attempt < targets_per_source * 4U;
                         ++attempt) {
                        const auto inst = static_cast<vtr_exact::InstId>(
                            random() % architecture.instance_count());
                        const Node target{inst, target_ports.pick(random)};
                        const TotalDelay delay = search.distance(target);
                        if (target != sources[index] &&
                            delay !=
                                vtr_exact::SingleSourceDijkstra::kUnreachable) {
                            output.push_back({target, delay});
                        }
                    }
                    const std::size_t finished = ++done;
                    if (finished % 50U == 0U || finished == source_count) {
                        std::cerr << "label_gen: " << finished << " / "
                                  << source_count << " sources\n";
                    }
                }
            } catch (...) {
                const std::lock_guard lock(error_mutex);
                error = std::current_exception();
                next = source_count;
            }
        };
        std::vector<std::thread> pool;
        for (unsigned index = 0; index < threads; ++index) {
            pool.emplace_back(worker);
        }
        for (std::thread& thread : pool) {
            thread.join();
        }
        if (error) {
            std::rethrow_exception(error);
        }

        const std::filesystem::path destination = argv[3];
        const std::filesystem::path temporary = destination.string() + ".tmp";
        {
            std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
            output << "From,To,delay\n";
            for (std::size_t index = 0; index < source_count; ++index) {
                const std::string from =
                    architecture.format_pin(sources[index]);
                for (const Label& label : labels[index]) {
                    output << from << ',' << architecture.format_pin(label.to)
                           << ',' << label.delay << '\n';
                }
            }
            output.close();
            if (!output) {
                throw vtr_exact::DataError(temporary.string() +
                                           ": failed while writing labels");
            }
        }
        std::filesystem::rename(temporary, destination);
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "vtr_exact_label_gen: " << error.what() << '\n';
        return 1;
    }
}
