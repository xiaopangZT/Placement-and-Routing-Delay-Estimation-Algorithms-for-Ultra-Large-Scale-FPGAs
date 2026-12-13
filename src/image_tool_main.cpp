// 离线工具：检查与改写嵌入前的原始镜像，估计各段压缩后的体积。不链接
// 进 estimate。
//
//   vtr_exact_image_tool ti-info <ti_tables.bin> [arch=<architecture.bin>]
//   vtr_exact_image_tool ti-sizes <ti_tables.bin> [arch=<architecture.bin>]
//       [ports=all|unseen:<ti_tables.bin>|<port>,<port>...]
//       [level=19] [threads=<n>]
//   vtr_exact_image_tool ti-residual <ti_tables.bin> arch=<architecture.bin>
//       pairs=twins|twins:<ti_tables.bin>|<port>=<base>[@<rotation>],...
//       [level=19] [threads=<n>]
//   vtr_exact_image_tool ti-borrow <in.bin> <out.bin> arch=<architecture.bin>
//       set=<port>=<owner>[@<rotation>],...
//   vtr_exact_image_tool ti-canon <in.bin> <out.bin> arch=<architecture.bin>
//       answers=<public-answers.csv> [threads=<n>]
//   vtr_exact_image_tool lookahead-sizes <router_lookahead.bin>
//       [level=19] [threads=<n>]
//   vtr_exact_image_tool lookahead-slim <router_lookahead.bin> <out.bin>
//   vtr_exact_image_tool zstd-size <file> [level=19] [threads=<n>]
//
// 所有命令的 window=<log> 用 2^log 字节的窗口并开启长距离匹配（与
// vtr_exact_compress_image 的同名选项相同）。
//
// ti-sizes：属主在所选端口中的平面表（镜像中的存储形式，以及不拆字节、
// 不做残差的原形）、近场、偏移表（存储形式，以及不做残差的单元差分）各自
// 拼接后的 zstd 体积；unseen:<镜像> 选出在另一镜像里没有自己平面表的端口。
// ti-residual：端口对 u=b@r 中 u 的表相对 b（lane 轮换 r）的残差体积；
// twins 为 A/B 双胞胎 S 线（ZS?A[k] 与 ZS?B[k]），twins:<镜像> 只取 u 在
// 另一镜像中没有自己平面表、b 有的对。
// ti-borrow：把端口 u 的远场偏移改为借用属主 owner 的偏移表（轮换 r），
// 平面与近场不变（挑选借用来源的实验）。
// ti-canon：远场偏移的无损规范化（TiImage::canonicalize_offsets，构建器
// 默认也做），目标为 answers 中出现的 To 端口。
// lookahead-sizes：router_lookahead.bin 各段的原始与压缩体积（v6 或 v7）。
// lookahead-slim：由 v6 镜像生成 v7 瘦身镜像（去掉位移表与端口对 / 方向 /
// 距离校准表，与 TI 表一起嵌入；见 lookahead_format.hpp）。
// zstd-size：整个文件压成一帧（与嵌入时相同）的体积。

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <regex>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/compressed_image.hpp"
#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/ti_format.hpp"
#include "vtr_exact/ti_image.hpp"
#include "vtr_exact/types.hpp"

namespace {

using vtr_exact::Architecture;
using vtr_exact::DataError;
using vtr_exact::PortId;
using vtr_exact::TiImage;

constexpr std::string_view kUsage =
    "usage: vtr_exact_image_tool ti-info <ti.bin> [arch=<architecture.bin>]\n"
    "       vtr_exact_image_tool ti-sizes <ti.bin> [arch=<architecture.bin>]\n"
    "           [ports=all|unseen:<ti.bin>|<port>,...] [level=<n>] "
    "[threads=<n>]\n"
    "       vtr_exact_image_tool ti-residual <ti.bin> "
    "arch=<architecture.bin>\n"
    "           pairs=twins|twins:<ti.bin>|<port>=<base>[@<rotation>],...\n"
    "           [level=<n>] [threads=<n>]\n"
    "       vtr_exact_image_tool ti-borrow <in.bin> <out.bin> "
    "arch=<architecture.bin>\n"
    "           set=<port>=<owner>[@<rotation>],...\n"
    "       vtr_exact_image_tool ti-canon <in.bin> <out.bin> "
    "arch=<architecture.bin>\n"
    "           answers=<public-answers.csv> [threads=<n>]\n"
    "       vtr_exact_image_tool lookahead-sizes <router_lookahead.bin> "
    "[level=<n>] [threads=<n>]\n"
    "       vtr_exact_image_tool lookahead-slim <router_lookahead.bin> "
    "<out.bin>\n"
    "       vtr_exact_image_tool zstd-size <file> [level=<n>] [threads=<n>]\n"
    "       (every command: [window=<log>] for long-distance matching)";

struct Options {
    std::vector<std::string> files;
    std::map<std::string, std::string, std::less<>> values;
    int level = 19;
    int window_log = 0;
    unsigned threads =
        std::max(1U, std::min(8U, std::thread::hardware_concurrency()));
};

[[nodiscard]] Options parse_options(int argc, char* argv[]) {
    Options options;
    for (int index = 2; index < argc; ++index) {
        const std::string_view argument = argv[index];
        const std::size_t equal = argument.find('=');
        if (equal == std::string_view::npos) {
            options.files.emplace_back(argument);
            continue;
        }
        const std::string key(argument.substr(0, equal));
        const std::string value(argument.substr(equal + 1U));
        if (key == "level") {
            options.level = std::stoi(value);
        } else if (key == "window") {
            options.window_log = std::stoi(value);
        } else if (key == "threads") {
            options.threads = static_cast<unsigned>(std::stoul(value));
        } else if (key == "arch" || key == "ports" || key == "pairs" ||
                   key == "set" || key == "answers") {
            options.values[key] = value;
        } else {
            throw std::invalid_argument("unknown option '" + key + "'\n" +
                                        std::string(kUsage));
        }
    }
    return options;
}

[[nodiscard]] std::vector<std::uint8_t> read_file(
    const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input || input.tellg() < 0) {
        throw DataError(path.string() + ": cannot read file");
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(input.tellg()));
    input.seekg(0);
    if (!input.read(reinterpret_cast<char*>(bytes.data()),
                    static_cast<std::streamsize>(bytes.size()))) {
        throw DataError(path.string() + ": cannot read file");
    }
    return bytes;
}

[[nodiscard]] std::optional<Architecture> load_architecture(
    const Options& options, bool required) {
    const auto found = options.values.find("arch");
    if (found == options.values.end()) {
        if (required) {
            throw std::invalid_argument("this command needs arch=<file>");
        }
        return std::nullopt;
    }
    const std::vector<std::uint8_t> image = read_file(found->second);
    return Architecture::load(std::span<const std::uint8_t>(image),
                              {.build_reverse_graph = false});
}

[[nodiscard]] std::string port_name(const std::optional<Architecture>& arch,
                                    PortId port) {
    if (arch && port < arch->port_count()) {
        return arch->port(port).name;
    }
    return "#" + std::to_string(port);
}

[[nodiscard]] PortId find_port(const Architecture& architecture,
                               std::string_view name) {
    for (std::size_t port = 0; port < architecture.port_count(); ++port) {
        if (architecture.port(static_cast<PortId>(port)).name == name) {
            return static_cast<PortId>(port);
        }
    }
    throw std::invalid_argument("unknown port '" + std::string(name) + "'");
}

[[nodiscard]] std::vector<std::string> split(std::string_view text,
                                             char separator) {
    std::vector<std::string> parts;
    while (true) {
        const std::size_t at = text.find(separator);
        parts.emplace_back(text.substr(0, at));
        if (at == std::string_view::npos) {
            return parts;
        }
        text.remove_prefix(at + 1U);
    }
}

[[nodiscard]] std::size_t compressed_size(std::span<const std::uint8_t> bytes,
                                          const Options& options) {
    if (bytes.empty()) {
        return 0;
    }
    return vtr_exact::compress_image(bytes, options.level, options.threads,
                                     options.window_log)
        .size();
}

void print_bytes(std::string_view what, std::size_t raw, std::size_t packed,
                 std::size_t count) {
    std::cout << std::left << std::setw(26) << what << std::right
              << " raw=" << std::setw(12) << raw << " zst=" << std::setw(11)
              << packed;
    if (count != 0U) {
        std::cout << " per_table=" << std::fixed << std::setprecision(1)
                  << static_cast<double>(packed) / static_cast<double>(count) /
                         1000.0
                  << "KB";
    }
    std::cout << '\n';
}

void ti_info(const Options& options) {
    if (options.files.size() != 1U) {
        throw std::invalid_argument(std::string(kUsage));
    }
    const TiImage image = TiImage::read(options.files[0]);
    const std::optional<Architecture> architecture =
        load_architecture(options, false);
    const vtr_exact::TiMetadata& metadata = image.metadata();
    std::cout << "format v" << vtr_exact::kTiVersion << ", grid "
              << metadata.grid_width << 'x' << metadata.grid_height
              << ", ports " << metadata.port_count << ", wires "
              << metadata.wire_count << ", blocks " << metadata.block_count
              << '\n';
    const auto bands =
        [](std::uint32_t count,
           const std::array<std::uint16_t, vtr_exact::kTiMaxBands>& limits) {
            std::string text;
            for (std::uint32_t band = 0;
                 band < std::min<std::uint32_t>(count, vtr_exact::kTiMaxBands);
                 ++band) {
                text += (band == 0U ? ", bands " : "/") +
                        std::to_string(limits[band]);
            }
            return text;
        };
    std::cout << "far cells " << metadata.cell_count << ": exact |dx| < "
              << metadata.exact_x << " (else mod " << metadata.modulo_x
              << bands(metadata.x_band_count, metadata.x_bands)
              << "), exact |dy| < " << metadata.exact_y << " (else mod "
              << metadata.modulo_y
              << bands(metadata.y_band_count, metadata.y_bands)
              << "), distance limits";
    const std::vector<std::uint16_t> bins = image.distance_bins();
    for (std::size_t distance = 1; distance < bins.size(); ++distance) {
        if (bins[distance] != bins[distance - 1U]) {
            std::cout << ' ' << distance;
        }
    }
    std::cout << "\nFrom ports " << metadata.source_count << ", plane tables "
              << image.plane_count() << ", offset tables "
              << image.offset_count() << ", payload " << metadata.payload_bytes
              << " bytes\n";
    const auto describe = [&](const char* what, std::size_t count,
                              auto&& table_of) {
        for (std::size_t table = 0; table < count; ++table) {
            const vtr_exact::TiTable entry = table_of(table);
            std::cout << what << ' ' << table << ' '
                      << port_name(architecture, entry.owner);
            if (entry.base != vtr_exact::kTiNoBase) {
                std::cout << " residual of "
                          << port_name(architecture, table_of(entry.base).owner)
                          << '@' << entry.rotation;
            }
            std::cout << '\n';
        }
    };
    describe("plane", image.plane_count(),
             [&](std::size_t table) { return image.plane_table(table); });
    describe("offset", image.offset_count(),
             [&](std::size_t table) { return image.offset_table(table); });
    for (const vtr_exact::TiSource& source : image.sources()) {
        const PortId plane = image.plane_table(source.plane).owner;
        const PortId offset = image.offset_table(source.offset).owner;
        const char* const kind = plane != source.port    ? "alias"
                                 : offset != source.port ? "hybrid"
                                                         : "own";
        std::cout << "source " << port_name(architecture, source.port) << ' '
                  << kind << ": planes " << port_name(architecture, plane)
                  << '@' << source.plane_rotation << ", offsets "
                  << port_name(architecture, offset) << '@'
                  << source.offset_rotation << '\n';
    }
}

void ti_sizes(const Options& options) {
    if (options.files.size() != 1U) {
        throw std::invalid_argument(std::string(kUsage));
    }
    const TiImage image = TiImage::read(options.files[0]);
    const std::optional<Architecture> architecture =
        load_architecture(options, false);
    std::set<PortId> owners;
    const auto ports = options.values.find("ports");
    const std::string selection =
        ports == options.values.end() ? "all" : ports->second;
    if (selection == "all") {
        for (const vtr_exact::TiSource& source : image.sources()) {
            owners.insert(source.port);
        }
    } else if (selection.starts_with("unseen:")) {
        const TiImage other = TiImage::read(selection.substr(7));
        for (const vtr_exact::TiSource& source : image.sources()) {
            if (!other.plane_table_of(source.port)) {
                owners.insert(source.port);
            }
        }
    } else {
        if (!architecture) {
            throw std::invalid_argument("ports=<names> needs arch=<file>");
        }
        for (const std::string& name : split(selection, ',')) {
            owners.insert(find_port(*architecture, name));
        }
    }
    std::vector<std::uint8_t> planes;
    std::vector<std::uint8_t> plain_planes;
    std::vector<std::uint8_t> near;
    std::vector<std::uint8_t> offsets;
    std::vector<std::uint8_t> plain_offsets;
    std::size_t plane_tables = 0;
    std::size_t offset_tables = 0;
    const vtr_exact::TiOffsetCoder coder(image);
    const std::size_t cells = image.metadata().cell_count;
    for (std::size_t table = 0; table < image.plane_count(); ++table) {
        if (!owners.contains(image.plane_table(table).owner)) {
            continue;
        }
        ++plane_tables;
        const auto plane = image.plane_bytes(table);
        planes.insert(planes.end(), plane.begin(), plane.end());
        const std::vector<std::uint8_t> plain =
            vtr_exact::u16_bytes(image.plane_values(table));
        plain_planes.insert(plain_planes.end(), plain.begin(), plain.end());
        const auto values = image.near_bytes(table);
        near.insert(near.end(), values.begin(), values.end());
    }
    for (std::size_t table = 0; table < image.offset_count(); ++table) {
        if (!owners.contains(image.offset_table(table).owner)) {
            continue;
        }
        ++offset_tables;
        const auto offset = image.offset_bytes(table);
        offsets.insert(offsets.end(), offset.begin(), offset.end());
        const std::vector<std::uint8_t> rows = image.offset_rows(table);
        for (std::size_t slot = 0; slot < vtr_exact::kTiSlots; ++slot) {
            const std::vector<std::uint8_t> coded =
                coder.encode(std::span<const std::uint8_t>(rows).subspan(
                    slot * cells, cells));
            plain_offsets.insert(plain_offsets.end(), coded.begin(),
                                 coded.end());
        }
    }
    std::cout << plane_tables << " plane tables, " << offset_tables
              << " offset tables, zstd level " << options.level << '\n';
    const std::size_t plane_size = compressed_size(planes, options);
    const std::size_t near_size = compressed_size(near, options);
    const std::size_t offset_size = compressed_size(offsets, options);
    print_bytes("planes (as stored)", planes.size(), plane_size, plane_tables);
    print_bytes("planes (plain)", plain_planes.size(),
                compressed_size(plain_planes, options), plane_tables);
    print_bytes("near", near.size(), near_size, plane_tables);
    print_bytes("offsets (as stored)", offsets.size(), offset_size,
                offset_tables);
    print_bytes("offsets (no residual)", plain_offsets.size(),
                compressed_size(plain_offsets, options), offset_tables);
    print_bytes("total (as stored)",
                planes.size() + near.size() + offsets.size(),
                plane_size + near_size + offset_size, 0);
}

// ZS{N,E,S,W}{A,B}[k] 的双胞胎：同方向、同 lane 的另一个 A/B 变体。
[[nodiscard]] std::optional<std::string> twin_of(std::string_view name) {
    static const std::regex pattern(R"(^ZS([NESW])([AB])\[(\d+)\]$)");
    std::cmatch match;
    if (!std::regex_match(name.begin(), name.end(), match, pattern)) {
        return std::nullopt;
    }
    return "ZS" + match[1].str() + (match[2].str() == "A" ? "B" : "A") + '[' +
           match[3].str() + ']';
}

// 端口对 u <- b@r（端口号；表按属主查找）。
struct ResidualPair {
    PortId port{};
    PortId base{};
    unsigned rotation{};
};

[[nodiscard]] unsigned parse_rotation(const std::string& text) {
    const unsigned long rotation = std::stoul(text);
    return static_cast<unsigned>(rotation % vtr_exact::kTiGroupCount);
}

[[nodiscard]] std::vector<ResidualPair> residual_pairs(
    const TiImage& image, const Architecture& architecture,
    std::string_view spec) {
    std::vector<ResidualPair> pairs;
    if (spec == "twins" || spec.starts_with("twins:")) {
        std::optional<TiImage> other;
        if (spec.starts_with("twins:")) {
            other.emplace(TiImage::read(std::string(spec.substr(6))));
        }
        for (std::size_t table = 0; table < image.plane_count(); ++table) {
            const PortId port = image.plane_table(table).owner;
            const std::string& name = architecture.port(port).name;
            const std::optional<std::string> twin = twin_of(name);
            if (!twin) {
                continue;
            }
            const PortId base = find_port(architecture, *twin);
            if (!image.plane_table_of(base)) {
                continue;
            }
            if (other) {
                // u 在另一镜像中没有自己的表（未见端口），b 有。
                if (other->plane_table_of(port) ||
                    !other->plane_table_of(base)) {
                    continue;
                }
            } else if (name[3] != 'B') {
                continue;  // 两端都有表：每对只报一次（B 相对 A）
            }
            pairs.push_back({port, base, 0U});
        }
        return pairs;
    }
    for (const std::string& item : split(spec, ',')) {
        const std::size_t equal = item.find('=');
        if (equal == std::string::npos) {
            throw std::invalid_argument("pair '" + item +
                                        "' must be <port>=<base>[@rotation]");
        }
        const std::size_t at = item.find('@', equal);
        const std::string base_name =
            item.substr(equal + 1U, at == std::string::npos ? std::string::npos
                                                            : at - equal - 1U);
        pairs.push_back({find_port(architecture, item.substr(0, equal)),
                         find_port(architecture, base_name),
                         at == std::string::npos
                             ? 0U
                             : parse_rotation(item.substr(at + 1U))});
    }
    return pairs;
}

void ti_residual(const Options& options) {
    if (options.files.size() != 1U) {
        throw std::invalid_argument(std::string(kUsage));
    }
    const TiImage image = TiImage::read(options.files[0]);
    const std::optional<Architecture> architecture =
        load_architecture(options, true);
    const auto spec = options.values.find("pairs");
    if (spec == options.values.end()) {
        throw std::invalid_argument("ti-residual needs pairs=<...>");
    }
    const std::vector<ResidualPair> pairs =
        residual_pairs(image, *architecture, spec->second);
    const vtr_exact::TiOffsetCoder coder(image);
    const std::size_t cells = image.metadata().cell_count;
    std::size_t totals[5] = {};
    std::cout << "port <- base@rotation: offsets own / residual / residual "
                 "coded, planes(byte split) own / residual (zstd bytes)\n";
    for (const ResidualPair& pair : pairs) {
        std::size_t sizes[5] = {};
        const auto offset = image.offset_table_of(pair.port);
        const auto offset_base = image.offset_table_of(pair.base);
        if (offset && offset_base) {
            const std::vector<std::uint8_t> rows = image.offset_rows(*offset);
            std::vector<std::uint8_t> coded;
            for (std::size_t slot = 0; slot < vtr_exact::kTiSlots; ++slot) {
                const std::vector<std::uint8_t> row =
                    coder.encode(std::span<const std::uint8_t>(rows).subspan(
                        slot * cells, cells));
                coded.insert(coded.end(), row.begin(), row.end());
            }
            sizes[0] = compressed_size(coded, options);
            sizes[1] = compressed_size(
                vtr_exact::ti_offset_residual(image, *offset, *offset_base,
                                              pair.rotation, false),
                options);
            sizes[2] = compressed_size(
                vtr_exact::ti_offset_residual(image, *offset, *offset_base,
                                              pair.rotation, true),
                options);
        }
        const auto plane = image.plane_table_of(pair.port);
        const auto plane_base = image.plane_table_of(pair.base);
        if (plane && plane_base) {
            sizes[3] = compressed_size(
                vtr_exact::split_u16_bytes(
                    vtr_exact::u16_bytes(image.plane_values(*plane))),
                options);
            sizes[4] = compressed_size(
                vtr_exact::split_u16_bytes(vtr_exact::ti_plane_residual(
                    image, *plane, *plane_base, pair.rotation)),
                options);
        }
        std::cout << architecture->port(pair.port).name << " <- "
                  << architecture->port(pair.base).name << '@' << pair.rotation
                  << ": offsets " << sizes[0] << " / " << sizes[1] << " / "
                  << sizes[2] << ", planes " << sizes[3] << " / " << sizes[4]
                  << '\n';
        for (std::size_t index = 0; index < 5U; ++index) {
            totals[index] += sizes[index];
        }
    }
    std::cout << pairs.size() << " pairs: offsets " << totals[0] << " / "
              << totals[1] << " / " << totals[2] << ", planes " << totals[3]
              << " / " << totals[4] << '\n';
}

void ti_borrow(const Options& options) {
    if (options.files.size() != 2U) {
        throw std::invalid_argument(std::string(kUsage));
    }
    TiImage image = TiImage::read(options.files[0]);
    const std::optional<Architecture> architecture =
        load_architecture(options, true);
    const auto spec = options.values.find("set");
    if (spec == options.values.end()) {
        throw std::invalid_argument("ti-borrow needs set=<...>");
    }
    for (const ResidualPair& pair :
         residual_pairs(image, *architecture, spec->second)) {
        std::optional<vtr_exact::TiSource> source = image.source_of(pair.port);
        const auto offset = image.offset_table_of(pair.base);
        if (!source || !offset) {
            throw std::invalid_argument(
                architecture->port(pair.port).name + " <- " +
                architecture->port(pair.base).name +
                ": needs a From port and an offset table owner");
        }
        source->offset = static_cast<std::uint16_t>(*offset);
        source->offset_rotation = static_cast<std::uint16_t>(pair.rotation);
        image.set_source(*source);
    }
    image.write(options.files[1]);
}

void ti_canon(const Options& options) {
    if (options.files.size() != 2U) {
        throw std::invalid_argument(std::string(kUsage));
    }
    TiImage image = TiImage::read(options.files[0]);
    const std::optional<Architecture> architecture =
        load_architecture(options, true);
    const auto answers = options.values.find("answers");
    if (answers == options.values.end()) {
        throw std::invalid_argument("ti-canon needs answers=<csv>");
    }
    // 答案 CSV 的第二列为 To pin（SRB_<x>_<y>/<port>）。
    std::ifstream input(answers->second);
    if (!input) {
        throw DataError(answers->second + ": cannot read file");
    }
    std::set<std::string> names;
    std::string line;
    std::getline(input, line);
    while (std::getline(input, line)) {
        const std::size_t first = line.find(',');
        const std::size_t second = line.find(',', first + 1U);
        const std::size_t slash = line.find('/', first + 1U);
        if (first == std::string::npos || slash == std::string::npos ||
            slash > second) {
            continue;
        }
        names.insert(line.substr(slash + 1U, second - slash - 1U));
    }
    std::vector<PortId> ports;
    for (const std::string& name : names) {
        ports.push_back(find_port(*architecture, name));
    }
    const vtr_exact::TiCanonicalStats stats =
        image.canonicalize_offsets(ports, options.threads);
    std::cout << stats.targets << " To ports (of " << ports.size()
              << " in the answers), kept " << stats.needed << " / "
              << stats.entries << " offset entries (" << std::fixed
              << std::setprecision(1)
              << 100.0 * static_cast<double>(stats.needed) /
                     static_cast<double>(
                         std::max<std::size_t>(stats.entries, 1U))
              << "%)\n";
    image.write(options.files[1]);
}

// router_lookahead.bin 各段（uint16 单元），顺序与 MapLookahead 的构造函数
// 相同；总长必须等于载荷，布局变化时会在这里报错。
// lookahead 镜像各段（名字与 uint16 个数，v7 中剖面模型的段为 0 个），
// version 为镜像的版本。
struct LookaheadSections {
    std::uint32_t version{};
    std::vector<std::pair<std::string, std::size_t>> sections;
};

// v7 瘦身镜像去掉的段（剖面模型）。
[[nodiscard]] bool profile_section(std::string_view name) {
    return name == "wire map" || name == "pair calibration" ||
           name == "direction calibration" || name == "distance calibration";
}

[[nodiscard]] LookaheadSections lookahead_sections(
    std::span<const std::uint8_t> image) {
    if (image.size() < vtr_exact::kLookaheadHeaderBytes ||
        !std::equal(vtr_exact::kLookaheadMagic.begin(),
                    vtr_exact::kLookaheadMagic.end(), image.begin())) {
        throw DataError("lookahead image has an invalid magic value");
    }
    const auto u32 = [&image](std::size_t offset) {
        std::uint32_t value = 0;
        for (unsigned byte = 0; byte < 4U; ++byte) {
            value |= static_cast<std::uint32_t>(image[offset + byte])
                     << (byte * 8U);
        }
        return value;
    };
    LookaheadSections result;
    result.version = u32(8);
    if ((result.version != vtr_exact::kLookaheadVersion &&
         result.version != vtr_exact::kLookaheadSlimVersion) ||
        u32(12) != vtr_exact::kLookaheadHeaderBytes) {
        throw DataError("lookahead format version is unsupported");
    }
    const bool profile = result.version == vtr_exact::kLookaheadVersion;
    const std::size_t width = u32(16);
    const std::size_t height = u32(20);
    const std::size_t ports = u32(24);
    const std::size_t wires = u32(28);
    const std::size_t short_classes = u32(72);
    const std::size_t instances = u32(76);
    const std::size_t plane = (2U * width - 1U) * (2U * height - 1U);
    const std::size_t payload_values =
        (image.size() - vtr_exact::kLookaheadHeaderBytes) / 2U;
    const auto value_at = [&image](std::size_t index) {
        const std::size_t offset =
            vtr_exact::kLookaheadHeaderBytes + 2U * index;
        return static_cast<std::size_t>(image[offset] |
                                        (image[offset + 1U] << 8U));
    };

    std::vector<std::pair<std::string, std::size_t>>& sections =
        result.sections;
    std::size_t cursor = 0;
    const auto take = [&](std::string name, std::size_t values) {
        if (!profile && profile_section(name)) {
            values = 0;
        }
        sections.emplace_back(std::move(name), values);
        cursor += values;
    };
    take("wire ports", wires);
    take("source costs", ports * wires);
    take("target costs", ports);
    take("local costs", ports * ports);
    take("wire map", wires * plane);
    take("target classes", ports);
    take("short-range map",
         short_classes * vtr_exact::kShortLookaheadPlane * wires);
    if (cursor + ports + 1U > payload_values) {
        throw DataError("lookahead layout does not match the payload");
    }
    const std::size_t reachable = value_at(cursor + ports);
    take("reachable offsets", ports + 1U);
    take("reachable entries", 2U * reachable);
    take("location codes", instances);
    if (cursor >= payload_values) {
        throw DataError("lookahead layout does not match the payload");
    }
    const std::size_t blocks = value_at(cursor);
    take("block count", 1U);
    take("block flags", blocks);
    const std::size_t pairs = ports * ports;
    take("pair calibration", pairs);
    take("direction calibration",
         pairs * vtr_exact::kCalibrationDirectionCount);
    take("distance calibration",
         pairs * vtr_exact::kCalibrationDirectionCount *
             vtr_exact::kCalibrationDistanceBucketCount);
    take("location calibration", vtr_exact::kLocationTableSize);
    take("obstacle calibration", vtr_exact::kObstacleTableSize);
    take("shape calibration", vtr_exact::kShapeTableSize);
    take("shape mod calibration", vtr_exact::kShapeModuloTableSize);
    if (cursor != payload_values) {
        throw DataError("lookahead layout does not match the payload");
    }
    return result;
}

void lookahead_sizes(const Options& options) {
    if (options.files.size() != 1U) {
        throw std::invalid_argument(std::string(kUsage));
    }
    const std::vector<std::uint8_t> image = read_file(options.files[0]);
    const LookaheadSections layout = lookahead_sections(image);
    std::size_t offset = vtr_exact::kLookaheadHeaderBytes;
    std::size_t raw_total = 0;
    std::size_t packed_total = 0;
    for (const auto& [name, values] : layout.sections) {
        const std::span<const std::uint8_t> bytes(image.data() + offset,
                                                  2U * values);
        const std::size_t packed = compressed_size(bytes, options);
        print_bytes(name, bytes.size(), packed, 0);
        raw_total += bytes.size();
        packed_total += packed;
        offset += bytes.size();
    }
    print_bytes("total (sections apart)", raw_total, packed_total, 0);
}

void lookahead_slim(const Options& options) {
    if (options.files.size() != 2U) {
        throw std::invalid_argument(std::string(kUsage));
    }
    const std::vector<std::uint8_t> image = read_file(options.files[0]);
    const LookaheadSections layout = lookahead_sections(image);
    if (layout.version != vtr_exact::kLookaheadVersion) {
        throw DataError("lookahead-slim needs a v6 image");
    }
    std::vector<std::uint8_t> payload;
    std::size_t offset = vtr_exact::kLookaheadHeaderBytes;
    for (const auto& [name, values] : layout.sections) {
        if (!profile_section(name)) {
            const std::span<const std::uint8_t> bytes(image.data() + offset,
                                                      2U * values);
            payload.insert(payload.end(), bytes.begin(), bytes.end());
        }
        offset += 2U * values;
    }
    // 头的其余字段（尺寸、指纹等）不变，只改版本、载荷大小与校验和。
    const auto u32 = [&image](std::size_t at) {
        std::uint32_t value = 0;
        for (unsigned byte = 0; byte < 4U; ++byte) {
            value |= static_cast<std::uint32_t>(image[at + byte])
                     << (byte * 8U);
        }
        return value;
    };
    const auto u64 = [&u32](std::size_t at) {
        return std::uint64_t{u32(at)} | (std::uint64_t{u32(at + 4U)} << 32U);
    };
    vtr_exact::LookaheadMetadata metadata;
    metadata.grid_width = u32(16);
    metadata.grid_height = u32(20);
    metadata.port_count = u32(24);
    metadata.wire_count = u32(28);
    metadata.dx_min = static_cast<std::int32_t>(u32(32));
    metadata.dx_max = static_cast<std::int32_t>(u32(36));
    metadata.dy_min = static_cast<std::int32_t>(u32(40));
    metadata.dy_max = static_cast<std::int32_t>(u32(44));
    metadata.architecture_fingerprint = u64(48);
    metadata.payload_bytes = payload.size();
    metadata.payload_checksum = vtr_exact::lookahead_checksum(payload);
    metadata.short_class_count = u32(72);
    metadata.instance_count = u32(76);
    std::vector<std::uint8_t> slim = vtr_exact::serialize_lookahead_header(
        metadata, vtr_exact::kLookaheadSlimVersion);
    slim.insert(slim.end(), payload.begin(), payload.end());
    const std::filesystem::path destination = options.files[1];
    const std::filesystem::path temporary = destination.string() + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        output.write(reinterpret_cast<const char*>(slim.data()),
                     static_cast<std::streamsize>(slim.size()));
        output.close();
        if (!output) {
            throw DataError(temporary.string() + ": cannot write image");
        }
    }
    std::filesystem::rename(temporary, destination);
    std::cerr << "lookahead-slim: " << image.size() << " -> " << slim.size()
              << " bytes\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc < 3) {
            throw std::invalid_argument(std::string(kUsage));
        }
        const std::string_view command = argv[1];
        const Options options = parse_options(argc, argv);
        if (options.level < 1 || options.level > 22 || options.threads == 0) {
            throw std::invalid_argument("level must be 1..22, threads >= 1");
        }
        if (command == "ti-info") {
            ti_info(options);
        } else if (command == "ti-sizes") {
            ti_sizes(options);
        } else if (command == "ti-residual") {
            ti_residual(options);
        } else if (command == "ti-borrow") {
            ti_borrow(options);
        } else if (command == "ti-canon") {
            ti_canon(options);
        } else if (command == "lookahead-sizes") {
            lookahead_sizes(options);
        } else if (command == "lookahead-slim") {
            lookahead_slim(options);
        } else if (command == "zstd-size") {
            if (options.files.size() != 1U) {
                throw std::invalid_argument(std::string(kUsage));
            }
            const std::vector<std::uint8_t> bytes = read_file(options.files[0]);
            print_bytes("frame", bytes.size(), compressed_size(bytes, options),
                        0);
        } else {
            throw std::invalid_argument("unknown command '" +
                                        std::string(command) + "'\n" +
                                        std::string(kUsage));
        }
        return 0;
    } catch (const std::invalid_argument& error) {
        std::cerr << "vtr_exact_image_tool: " << error.what() << '\n';
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "vtr_exact_image_tool: " << error.what() << '\n';
        return 1;
    }
}
