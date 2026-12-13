// 构建期工具：从架构 JSON 与公开答案（只用来确定 From / To 端口集合与 To
// 端口频率）生成平移不变精确表 ti_tables.bin。
//
//   vtr_exact_build_ti <arch-dir> <public-answers.csv> <ti_tables.bin>
//                      [threads] [aliases=own|candidates|none|borrow]
//                      [full=<n>] [cells=<exact_x>,<exact_y>,<limit>...]
//                      [xbands=<limit>,...] [ybands=<limit>,...]
//                      [canon=on|off] [ports=answers|all]
//
// ports=all（决赛用）：端口集合不取自公开答案，而是全部端口——From 为有出边
// （Arc 或 Net）且不是任何 Net 终点的端口（站点输出与全部 Z*，含 ZQ；Net
// 终点 I_w 在运行期借驱动端的表），规范化面向全部有 Arc 入边的 To 端口
// （站点输入与全部 Z*；只经 Net 到达的 I_w 在运行期归约到驱动端）。
// ports=answers（默认）为下面的公开答案口径。
//
// 公开答案中的 From 端口各有自己的表。与它们同一拓扑类别
// （calibration_classes）的其余候选端口：aliases=own（默认）全部建自己的
// 表；aliases=candidates 建混合表（自己的平面与近场；有公开双胞胎时偏移
// 也自己拟合，否则借用同类端口的偏移），full=<n>（默认 9）再给自己拟合
// 偏移后 TI 部分得分提高最多的 n 个混合端口建偏移表；aliases=borrow 只
// 借用同类端口的表（v2 的别名）；aliases=none 不处理。cells、xbands 与
// ybands 覆盖默认的远场单元划分（TiCellOptions；xbands= 不带值为不分带）。
//
// canon=on（默认）最后做远场偏移的无损规范化（TiImage::canonicalize_offsets）：
// 对公开答案中出现的 To 端口，从不取得 W 模型最小值的偏移项改成单元差分
// 的预测值，压缩后小约 40%，这些 To 端口的 TI 代价不变；其余 To 端口不再
// 作 TI To 端口（走剖面回退）。canon=off 保留全部偏移，任何有到达线的端口
// 都可作 TI To 端口（体积超出提交上限，只用于实验）。

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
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
#include "vtr_exact/ti_builder.hpp"
#include "vtr_exact/ti_image.hpp"
#include "vtr_exact/types.hpp"

namespace {

// 提交版的混合端口升格数（见文件头）。
constexpr std::size_t kDefaultExtraFull = 9;

void write_atomically(const std::filesystem::path& destination,
                      std::span<const std::uint8_t> image) {
    const std::filesystem::path temporary = destination.string() + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        if (!output) {
            throw vtr_exact::DataError(temporary.string() +
                                       ": cannot create table file");
        }
        output.write(reinterpret_cast<const char*>(image.data()),
                     static_cast<std::streamsize>(image.size()));
        output.close();
        if (!output) {
            throw vtr_exact::DataError(temporary.string() +
                                       ": failed while writing table");
        }
    }
    std::filesystem::rename(temporary, destination);
}

[[nodiscard]] std::vector<std::uint32_t> parse_numbers(std::string_view text) {
    std::vector<std::uint32_t> numbers;
    while (!text.empty()) {
        const std::size_t comma = text.find(',');
        const unsigned long value =
            std::stoul(std::string(text.substr(0, comma)));
        if (value > 0xFFFFU) {
            throw std::invalid_argument("cell option value is too large");
        }
        numbers.push_back(static_cast<std::uint32_t>(value));
        text = comma == std::string_view::npos ? std::string_view{}
                                               : text.substr(comma + 1U);
    }
    return numbers;
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc < 4) {
            throw std::invalid_argument(
                "usage: vtr_exact_build_ti <arch-dir> <public-answers.csv> "
                "<ti_tables.bin> [threads] "
                "[aliases=own|candidates|none|borrow] [full=<n>] "
                "[cells=<exact_x>,<exact_y>,<limit>...] "
                "[xbands=<limit>,...] [ybands=<limit>,...] [canon=on|off] "
                "[ports=answers|all]");
        }
        // 每个线程约 100 MB 搜索状态；默认最多 8 线程，与标签生成一致。
        unsigned threads =
            std::max(1U, std::min(8U, std::thread::hardware_concurrency()));
        bool extras = true;
        bool canonical = true;
        bool all_ports = false;
        vtr_exact::TiExtraMode mode = vtr_exact::TiExtraMode::kOwn;
        std::size_t extra_full = kDefaultExtraFull;
        vtr_exact::TiCellOptions cells;
        for (int index = 4; index < argc; ++index) {
            const std::string_view option = argv[index];
            if (option == "aliases=none") {
                extras = false;
            } else if (option == "aliases=candidates") {
                extras = true;
                mode = vtr_exact::TiExtraMode::kHybrid;
            } else if (option == "aliases=own") {
                extras = true;
                mode = vtr_exact::TiExtraMode::kOwn;
            } else if (option == "aliases=borrow") {
                extras = true;
                mode = vtr_exact::TiExtraMode::kAlias;
            } else if (option == "canon=on") {
                canonical = true;
            } else if (option == "canon=off") {
                canonical = false;
            } else if (option == "ports=all") {
                all_ports = true;
            } else if (option == "ports=answers") {
                all_ports = false;
            } else if (option.starts_with("full=")) {
                extra_full = std::stoul(std::string(option.substr(5)));
            } else if (option.starts_with("cells=")) {
                const std::vector<std::uint32_t> numbers =
                    parse_numbers(option.substr(6));
                if (numbers.size() < 2U) {
                    throw std::invalid_argument(
                        "cells= needs at least 2 values");
                }
                cells.exact_x = numbers[0];
                cells.exact_y = numbers[1];
                cells.distance_limits.assign(numbers.begin() + 2,
                                             numbers.end());
            } else if (option.starts_with("xbands=")) {
                cells.x_bands = parse_numbers(option.substr(7));
            } else if (option.starts_with("ybands=")) {
                cells.y_bands = parse_numbers(option.substr(7));
            } else if (index == 4 && !option.empty() &&
                       option.find_first_not_of("0123456789") ==
                           std::string_view::npos) {
                threads = static_cast<unsigned>(std::stoul(argv[index]));
            } else {
                throw std::invalid_argument("unknown option '" +
                                            std::string(option) + "'");
            }
        }
        // Gap Block 描述只在 JSON 加载时保留，必须从架构目录加载。
        const vtr_exact::Architecture architecture =
            vtr_exact::Architecture::load(std::filesystem::path(argv[1]),
                                          {.build_reverse_graph = false});
        std::set<vtr_exact::PortId> from;
        std::vector<double> to_weight(architecture.port_count(), 0.0);
        if (all_ports) {
            std::vector<bool> net_target(architecture.port_count(), false);
            for (const vtr_exact::NetTemplate& net : architecture.nets()) {
                net_target[net.to] = true;
            }
            for (std::size_t index = 0; index < architecture.port_count();
                 ++index) {
                const auto port = static_cast<vtr_exact::PortId>(index);
                if (!net_target[index] &&
                    (!architecture.outgoing_arcs(port).empty() ||
                     architecture.net_index(port).has_value())) {
                    from.insert(port);
                }
                if (!architecture.incoming_arcs(port).empty()) {
                    to_weight[index] = 1.0;
                }
            }
        } else {
            vtr_exact::QueryCsvReader reader(std::filesystem::path(argv[2]),
                                             architecture);
            vtr_exact::QueryRecord record;
            while (reader.next(record)) {
                from.insert(record.from.port);
                to_weight[record.to.port] += 1.0;
            }
        }
        std::vector<vtr_exact::PortId> extra_ports;
        if (extras) {
            const vtr_exact::CalibrationClasses classes =
                vtr_exact::calibration_classes(architecture);
            std::set<std::uint32_t> from_classes;
            for (const vtr_exact::PortId port : from) {
                from_classes.insert(classes.ports[port]);
            }
            for (std::size_t index = 0; index < architecture.port_count();
                 ++index) {
                const auto port = static_cast<vtr_exact::PortId>(index);
                if (from_classes.contains(classes.ports[port]) &&
                    !from.contains(port) &&
                    (!architecture.outgoing_arcs(port).empty() ||
                     architecture.net_index(port).has_value())) {
                    extra_ports.push_back(port);
                }
            }
        }
        const std::vector<vtr_exact::PortId> from_ports(from.begin(),
                                                        from.end());
        std::vector<std::uint8_t> image = vtr_exact::build_ti_image(
            architecture, from_ports, extra_ports, to_weight,
            {.threads = threads,
             .verbose = true,
             .cells = cells,
             .extra = mode,
             .extra_full = extra_full});
        if (canonical) {
            std::vector<vtr_exact::PortId> to_ports;
            for (std::size_t port = 0; port < to_weight.size(); ++port) {
                if (to_weight[port] > 0.0) {
                    to_ports.push_back(static_cast<vtr_exact::PortId>(port));
                }
            }
            vtr_exact::TiImage ti(std::move(image));
            const vtr_exact::TiCanonicalStats stats =
                ti.canonicalize_offsets(to_ports, threads);
            std::cerr << "ti_tables: canonical offsets for " << stats.targets
                      << " To ports, kept " << stats.needed << " / "
                      << stats.entries << " entries\n";
            image.assign(ti.bytes().begin(), ti.bytes().end());
        }
        write_atomically(argv[3], image);
        std::cerr << "ti_tables: wrote " << image.size() << " bytes\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "vtr_exact_build_ti: " << error.what() << '\n';
        return 1;
    }
}
