// 离线实验工具：与 estimate 相同的分块流水线（RequestChunkReader →
// MapLookahead::estimate_batch → ResultCsvWriter），但表从未压缩的原始
// 镜像文件读入，便于不重新编译 estimate 就比较不同的 TI 镜像、分块大小，
// 并按阶段统计线程 CPU 时间。同一组镜像下输出与 estimate 逐字节相同。
// 不链接进 estimate，也不改变官方接口。
//
//   vtr_exact_estimate_lab -arch <architecture.bin>
//       -lookahead <router_lookahead.bin> [-ti <ti_tables.bin>]
//       -in <request.csv> [-out <result.csv>] [-chunk-mb <n>]
//       [-out-kb <n>] [-stop parse|estimate] [-timing]
//
// -chunk-mb 与 -out-kb 覆盖读取分块与写出缓冲的大小（默认与 estimate
// 相同）。
// -stop parse 只读取解析；-stop estimate 解析并估计但不写出（两者都不需要
// -out）。-timing 在 stderr 打印启动与各阶段的线程 CPU 时间（每行纳秒）。

#include <time.h>

#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/compressed_image.hpp"
#include "vtr_exact/csv.hpp"
#include "vtr_exact/lookahead.hpp"
#include "vtr_exact/ti_tables.hpp"

namespace {

using vtr_exact::DataError;
using vtr_exact::ImageBuffer;

constexpr std::string_view kUsage =
    "usage: vtr_exact_estimate_lab -arch <architecture.bin> "
    "-lookahead <router_lookahead.bin> [-ti <ti_tables.bin>] "
    "-in <request.csv> [-out <result.csv>] [-chunk-mb <n>] [-out-kb <n>] "
    "[-stop parse|estimate] [-timing]";

enum class Stop : std::uint8_t { kNone, kParse, kEstimate };

struct Arguments {
    std::filesystem::path architecture;
    std::filesystem::path lookahead;
    std::optional<std::filesystem::path> ti;
    std::filesystem::path input;
    std::optional<std::filesystem::path> output;
    std::size_t chunk_bytes = vtr_exact::RequestChunkReader::kDefaultChunkBytes;
    std::size_t output_bytes = vtr_exact::ResultCsvWriter::kDefaultBufferBytes;
    Stop stop = Stop::kNone;
    bool timing = false;
};

[[nodiscard]] Arguments parse_arguments(int argc, char* argv[]) {
    Arguments result;
    bool have_architecture = false;
    bool have_lookahead = false;
    bool have_input = false;
    for (int index = 1; index < argc; ++index) {
        const std::string_view option = argv[index];
        if (option == "-timing") {
            result.timing = true;
            continue;
        }
        if (index + 1 >= argc) {
            throw std::invalid_argument(std::string(kUsage));
        }
        const std::string value = argv[++index];
        if (option == "-arch") {
            result.architecture = value;
            have_architecture = true;
        } else if (option == "-lookahead") {
            result.lookahead = value;
            have_lookahead = true;
        } else if (option == "-ti") {
            result.ti = value;
        } else if (option == "-in") {
            result.input = value;
            have_input = true;
        } else if (option == "-out") {
            result.output = value;
        } else if (option == "-chunk-mb") {
            const unsigned long megabytes = std::stoul(value);
            if (megabytes == 0 || megabytes > 1024) {
                throw std::invalid_argument("-chunk-mb must be 1..1024");
            }
            result.chunk_bytes = static_cast<std::size_t>(megabytes) << 20U;
        } else if (option == "-out-kb") {
            const unsigned long kilobytes = std::stoul(value);
            if (kilobytes < 64 || kilobytes > (1UL << 20U) ||
                kilobytes % 4U != 0U) {
                throw std::invalid_argument(
                    "-out-kb must be a multiple of 4 in 64..1048576");
            }
            result.output_bytes = static_cast<std::size_t>(kilobytes) << 10U;
        } else if (option == "-stop") {
            if (value == "parse") {
                result.stop = Stop::kParse;
            } else if (value == "estimate") {
                result.stop = Stop::kEstimate;
            } else {
                throw std::invalid_argument("-stop must be parse or estimate");
            }
        } else {
            throw std::invalid_argument("unknown option '" +
                                        std::string(option) + "'\n" +
                                        std::string(kUsage));
        }
    }
    if (!have_architecture || !have_lookahead || !have_input ||
        (result.stop == Stop::kNone) != result.output.has_value()) {
        throw std::invalid_argument(std::string(kUsage));
    }
    return result;
}

// 读入 2 MiB 对齐的缓冲（与 estimate 解压出的镜像相同的对齐与大页提示）。
[[nodiscard]] ImageBuffer read_image(const std::filesystem::path& path) {
    std::FILE* file = std::fopen(path.c_str(), "rb");
    if (file == nullptr) {
        throw DataError(path.string() + ": cannot open image");
    }
    std::fseek(file, 0, SEEK_END);
    const long size = std::ftell(file);
    std::fseek(file, 0, SEEK_SET);
    if (size <= 0) {
        std::fclose(file);
        throw DataError(path.string() + ": image is empty");
    }
    ImageBuffer buffer(static_cast<std::size_t>(size));
    const std::size_t read = std::fread(buffer.bytes().data(), 1,
                                        static_cast<std::size_t>(size), file);
    std::fclose(file);
    if (read != static_cast<std::size_t>(size)) {
        throw DataError(path.string() + ": cannot read image");
    }
    return buffer;
}

[[nodiscard]] std::uint64_t thread_cpu_ns() {
    timespec now{};
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &now);
    return static_cast<std::uint64_t>(now.tv_sec) * 1000000000ULL +
           static_cast<std::uint64_t>(now.tv_nsec);
}

void report(std::string_view phase, std::uint64_t nanoseconds,
            std::uint64_t rows) {
    std::cerr << "estimate_lab: " << phase << ' '
              << static_cast<double>(nanoseconds) / 1e9 << " s";
    if (rows != 0U) {
        std::cerr << ", "
                  << static_cast<double>(nanoseconds) /
                         static_cast<double>(rows)
                  << " ns/row";
    }
    std::cerr << '\n';
}

void run(const Arguments& arguments) {
    const std::uint64_t start = thread_cpu_ns();
    const vtr_exact::Architecture architecture = [&] {
        const ImageBuffer image = read_image(arguments.architecture);
        return vtr_exact::Architecture::load(image.bytes(),
                                             {.build_reverse_graph = false});
    }();
    const ImageBuffer lookahead_image = read_image(arguments.lookahead);
    vtr_exact::MapLookahead lookahead(lookahead_image.bytes(), architecture);
    ImageBuffer ti_image;
    std::optional<vtr_exact::TiTables> ti_tables;
    if (arguments.ti) {
        ti_image = read_image(*arguments.ti);
        ti_tables.emplace(ti_image.bytes(), architecture);
        lookahead.attach_ti_tables(&*ti_tables);
    }
    const std::uint64_t loaded = thread_cpu_ns();

    vtr_exact::RequestChunkReader reader(arguments.input, architecture,
                                         arguments.chunk_bytes);
    reader.set_buckets(lookahead.request_buckets());
    std::optional<vtr_exact::ResultCsvWriter> output;
    if (arguments.output) {
        output.emplace(*arguments.output, true, arguments.output_bytes);
        output->write_header();
    }
    vtr_exact::RequestChunk chunk;
    vtr_exact::EstimateScratch scratch;
    std::vector<vtr_exact::TotalDelay> delays;
    std::uint64_t rows = 0;
    std::uint64_t parse_ns = 0;
    std::uint64_t estimate_ns = 0;
    std::uint64_t write_ns = 0;
    while (true) {
        const std::uint64_t before_parse = thread_cpu_ns();
        const bool more = reader.next_chunk(chunk);
        const std::uint64_t after_parse = thread_cpu_ns();
        parse_ns += after_parse - before_parse;
        if (!more) {
            break;
        }
        rows += chunk.rows;
        if (arguments.stop == Stop::kParse) {
            continue;
        }
        delays.resize(chunk.rows);
        lookahead.estimate_buckets(architecture, chunk.buckets,
                                   chunk.bucket_keys(), delays, scratch);
        const std::uint64_t after_estimate = thread_cpu_ns();
        estimate_ns += after_estimate - after_parse;
        if (output) {
            output->write_chunk(chunk, delays);
            write_ns += thread_cpu_ns() - after_estimate;
        }
    }
    if (output) {
        const std::uint64_t before_close = thread_cpu_ns();
        output->close();
        write_ns += thread_cpu_ns() - before_close;
    }
    if (arguments.timing) {
        std::cerr << "estimate_lab: " << rows << " rows, chunk "
                  << (arguments.chunk_bytes >> 20U) << " MB, output buffer "
                  << (arguments.output_bytes >> 10U) << " KB, direct input "
                  << (reader.direct_io() ? "yes" : "no") << '\n';
        report("startup", loaded - start, 0);
        report("parse", parse_ns, rows);
        if (arguments.stop != Stop::kParse) {
            report("estimate", estimate_ns, rows);
        }
        if (output) {
            report("write", write_ns, rows);
        }
        report("total", thread_cpu_ns() - start, rows);
    }
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        run(parse_arguments(argc, argv));
        return 0;
    } catch (const std::invalid_argument& error) {
        std::cerr << "vtr_exact_estimate_lab: " << error.what() << '\n';
        return 2;
    } catch (const std::exception& error) {
        std::cerr << "vtr_exact_estimate_lab: " << error.what() << '\n';
        return 1;
    }
}
