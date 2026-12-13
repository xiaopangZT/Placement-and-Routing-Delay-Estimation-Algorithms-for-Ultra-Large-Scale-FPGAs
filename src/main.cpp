#include <cstdint>
#include <filesystem>
#include <iostream>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#if defined(__linux__)
#include <sys/mman.h>
#include <unistd.h>
#endif

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/compressed_image.hpp"
#include "vtr_exact/csv.hpp"
#include "vtr_exact/lookahead.hpp"
#if !defined(VTR_EXACT_PREBUILD_LOOKAHEAD)
#include "vtr_exact/lookahead_builder.hpp"
#endif

// 由 embedded_architecture.S 通过 .incbin 嵌入：zstd 压缩的架构与可选前瞻
// （及 TI 表），或原始校准 CSV。
extern "C" {
extern const unsigned char vtr_exact_architecture_start[];
extern const unsigned char vtr_exact_architecture_end[];
#if defined(VTR_EXACT_PREBUILD_LOOKAHEAD)
extern const unsigned char vtr_exact_lookahead_start[];
extern const unsigned char vtr_exact_lookahead_end[];
#if defined(VTR_EXACT_TI_TABLES)
extern const unsigned char vtr_exact_ti_tables_start[];
extern const unsigned char vtr_exact_ti_tables_end[];
#endif
#else
extern const unsigned char vtr_exact_calibration_csv_start[];
extern const unsigned char vtr_exact_calibration_csv_end[];
#endif
}

namespace {

struct Arguments {
    std::filesystem::path input;
    std::filesystem::path output;
};

constexpr std::string_view kUsage =
    "usage: estimate -in <request.csv> -out <result.csv>";

[[nodiscard]] Arguments parse_arguments(int argc, char* argv[]) {
    if (argc != 5) {
        throw std::invalid_argument(std::string(kUsage));
    }

    Arguments result;
    bool have_input = false;
    bool have_output = false;
    for (int index = 1; index < argc; index += 2) {
        const std::string_view option = argv[index];
        if (option == "-in" && !have_input) {
            result.input = argv[index + 1];
            have_input = true;
        } else if (option == "-out" && !have_output) {
            result.output = argv[index + 1];
            have_output = true;
        } else {
            throw std::invalid_argument("unknown or duplicate option '" +
                                        std::string(option) + "'\n" +
                                        std::string(kUsage));
        }
    }
    if (!have_input || !have_output) {
        throw std::invalid_argument(std::string(kUsage));
    }
    return result;
}

[[nodiscard]] std::span<const std::uint8_t> embedded_bytes(
    const unsigned char* begin, const unsigned char* end,
    std::string_view what) {
    const std::uintptr_t first = reinterpret_cast<std::uintptr_t>(begin);
    const std::uintptr_t last = reinterpret_cast<std::uintptr_t>(end);
    if (last < first) {
        throw vtr_exact::DataError(std::string(what) +
                                   ": invalid embedded bounds");
    }
    return {begin, static_cast<std::size_t>(last - first)};
}

// 嵌入帧解压之后不再读：把帧所在的整页从常驻内存放掉（可执行文件的只读
// 文件映射页，需要时会从文件重新读入）。三个帧约 85 MB，峰值内存相应降低。
void release_embedded(const unsigned char* begin,
                      const unsigned char* end) noexcept {
#if defined(__linux__)
    const long page_size = sysconf(_SC_PAGESIZE);
    if (page_size <= 0) {
        return;
    }
    const auto page = static_cast<std::uintptr_t>(page_size);
    const std::uintptr_t first =
        (reinterpret_cast<std::uintptr_t>(begin) + page - 1U) & ~(page - 1U);
    const std::uintptr_t last =
        reinterpret_cast<std::uintptr_t>(end) & ~(page - 1U);
    if (last > first) {
        static_cast<void>(madvise(reinterpret_cast<void*>(first), last - first,
                                  MADV_DONTNEED));
    }
#else
    static_cast<void>(begin);
    static_cast<void>(end);
#endif
}

// 主循环：读入一块请求（约 64 MB 文本、约两百万行，解析时直接按 From
// 端口分桶），批量估计后按原顺序写出。块要足够大，每个桶才有足够多的行
// 复用同一张平面。
void estimate(const Arguments& arguments,
              const vtr_exact::Architecture& architecture,
              const vtr_exact::MapLookahead& lookahead) {
    vtr_exact::RequestChunkReader reader(arguments.input, architecture);
    reader.set_buckets(lookahead.request_buckets());
    vtr_exact::ResultCsvWriter output(arguments.output);
    output.write_header();

    vtr_exact::RequestChunk chunk;
    vtr_exact::EstimateScratch scratch;
    std::vector<vtr_exact::TotalDelay> delays;
    while (reader.next_chunk(chunk)) {
        delays.resize(chunk.rows);
        // 主路径：不跑最短路，直接用预计算 Map Lookahead 估计。
        lookahead.estimate_buckets(architecture, chunk.buckets,
                                   chunk.bucket_keys(), delays, scratch);
        output.write_chunk(chunk, delays);
    }
    output.close();
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        std::ios::sync_with_stdio(false);
        const Arguments arguments = parse_arguments(argc, argv);
        // estimate 不需要反向图，跳过可显著省内存/启动时间。
        // Architecture 复制所需数据，解压缓冲在加载后即可释放。
        // 嵌入镜像已由 decompress_image 核对帧的校验和：载荷不再求和，指纹
        // 取镜像头里的值（构建期已与前瞻 / TI 表的指纹核对），各省约 50 ms。
        const vtr_exact::Architecture architecture = [] {
            const vtr_exact::ImageBuffer image = vtr_exact::decompress_image(
                embedded_bytes(vtr_exact_architecture_start,
                               vtr_exact_architecture_end, "architecture"),
                "architecture");
            release_embedded(vtr_exact_architecture_start,
                             vtr_exact_architecture_end);
            return vtr_exact::Architecture::load(
                image.bytes(),
                {.build_reverse_graph = false, .verify_payload = false});
        }();
#if defined(VTR_EXACT_PREBUILD_LOOKAHEAD)
        // MapLookahead 直接引用镜像，缓冲须活到 estimate 结束。
        const vtr_exact::ImageBuffer lookahead_image =
            vtr_exact::decompress_image(
                embedded_bytes(vtr_exact_lookahead_start,
                               vtr_exact_lookahead_end, "lookahead"),
                "lookahead");
        release_embedded(vtr_exact_lookahead_start, vtr_exact_lookahead_end);
        vtr_exact::MapLookahead lookahead(lookahead_image.bytes(), architecture,
                                          true, false);
#if defined(VTR_EXACT_TI_TABLES)
        // TI 表在解压缓冲里原地解码，缓冲同样须活到 estimate 结束。
        // decompress_image 已核对压缩帧的校验和，不再对解压出的约 1 GB
        // 载荷求和（单独运行约省 0.2 s）。
        vtr_exact::ImageBuffer ti_image = vtr_exact::decompress_image(
            embedded_bytes(vtr_exact_ti_tables_start, vtr_exact_ti_tables_end,
                           "ti tables"),
            "ti tables");
        release_embedded(vtr_exact_ti_tables_start, vtr_exact_ti_tables_end);
        const vtr_exact::TiTables ti_tables(ti_image.bytes(), architecture,
                                            false);
        lookahead.attach_ti_tables(&ti_tables);
#endif
        estimate(arguments, architecture, lookahead);
#else
        const std::vector<std::uint8_t> lookahead_image =
            vtr_exact::build_lookahead_image(
                architecture, embedded_bytes(vtr_exact_calibration_csv_start,
                                             vtr_exact_calibration_csv_end,
                                             "calibration csv"));
        const vtr_exact::MapLookahead lookahead(lookahead_image, architecture);
        estimate(arguments, architecture, lookahead);
#endif
        return 0;
    } catch (const std::invalid_argument& error) {
        std::cerr << "estimate: " << error.what() << '\n';
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "estimate: " << error.what() << '\n';
        return 1;
    }
}
