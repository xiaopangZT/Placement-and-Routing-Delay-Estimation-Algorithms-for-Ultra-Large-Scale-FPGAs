// 运行期模块的聚焦测试：分块请求读取（SWAR 快路径与通用路径）、结果写出
// （含 O_DIRECT 尾部）、pin 快路径、zstd 嵌入帧、源端口平面、第一跳展开、
// 不规则第一跳分组、批量估计与逐行估计逐值一致、单源精确最短路，以及
// TI 表（镜像校验、运行期解码与离线库逐值一致、近场与端口图精确最短路
// 逐点一致（含混合端口、残差双胞胎、借用驱动端表的到达端口）、估计
// 精度）。用法：
//   test_runtime <architecture.bin> <router_lookahead.bin> <check.csv> <tmp>
//                [ti_tables.bin]

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <optional>
#include <queue>
#include <random>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/compressed_image.hpp"
#include "vtr_exact/csv.hpp"
#include "vtr_exact/lookahead.hpp"
#include "vtr_exact/lookahead_builder.hpp"
#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/single_source.hpp"
#include "vtr_exact/ti_format.hpp"
#include "vtr_exact/ti_image.hpp"
#include "vtr_exact/ti_tables.hpp"

namespace {

using namespace vtr_exact;

int failures = 0;

void check(bool condition, std::string_view what) {
    if (!condition) {
        std::cerr << "FAILED: " << what << '\n';
        ++failures;
    }
}

template <typename Function>
std::string error_of(Function&& function) {
    try {
        function();
    } catch (const std::exception& error) {
        return error.what();
    }
    return {};
}

std::vector<std::uint8_t> read_file(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(input), {}};
}

void write_file(const std::filesystem::path& path, std::string_view text) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    output.write(text.data(), static_cast<std::streamsize>(text.size()));
}

// 每行 "From 文本|To 文本|inst:port>inst:port"（文本即写出时用的文本）。
// buckets 不为空时按它分桶读取，再按 keys 与各桶游标还原输入顺序。
std::vector<std::string> read_all(const std::filesystem::path& path,
                                  const Architecture& architecture,
                                  std::size_t chunk_bytes,
                                  const RequestBucketMap* buckets = nullptr,
                                  bool simd = true) {
    RequestChunkReader reader(path, architecture, chunk_bytes);
    reader.set_simd(simd);
    if (buckets != nullptr) {
        reader.set_buckets(*buckets);
    }
    RequestChunk chunk;
    std::vector<std::string> result;
    while (reader.next_chunk(chunk)) {
        std::vector<std::size_t> cursors(chunk.buckets.size(), 0);
        bool keyed = chunk.bucketed == (buckets != nullptr);
        std::size_t generic = 0;
        for (std::size_t index = 0; index < chunk.rows; ++index) {
            std::string from_text;
            std::string to_text;
            if (chunk.text_length[index] != 0) {
                const std::string_view text(
                    chunk.text + chunk.text_offset[index],
                    chunk.text_length[index]);
                const std::size_t comma = text.find(',');
                from_text = std::string(text.substr(0, comma));
                to_text = std::string(text.substr(comma + 1U));
            } else {
                from_text = chunk.generic[generic].first;
                to_text = chunk.generic[generic].second;
                ++generic;
            }
            RequestEndpoints request;
            if (buckets != nullptr) {
                const std::uint16_t key = chunk.bucket_keys()[index];
                request = chunk.buckets[key].rows()[cursors[key]++];
                keyed = keyed && key == buckets->bucket(request.from_port,
                                                        request.to_port);
            } else {
                request = chunk.requests()[index];
            }
            result.push_back(from_text + '|' + to_text + '|' +
                             std::to_string(architecture.instance_at(
                                 request.from_x, request.from_y)) +
                             ':' + std::to_string(request.from_port) + '>' +
                             std::to_string(architecture.instance_at(
                                 request.to_x, request.to_y)) +
                             ':' + std::to_string(request.to_port));
        }
        check(generic == chunk.generic.size(),
              "every decoded row is referenced once");
        for (std::size_t bucket = 0; bucket < cursors.size(); ++bucket) {
            keyed = keyed && cursors[bucket] == chunk.buckets[bucket].size;
        }
        check(keyed, "bucketed rows follow the bucket map exactly once");
    }
    return result;
}

// 与原逐行读取相同的期望结果：按逗号切分后用 parse_pin 解析。
std::string expected_row(const Architecture& architecture,
                         std::string_view from_text, std::string_view to_text) {
    const Node from = architecture.parse_pin(from_text);
    const Node to = architecture.parse_pin(to_text);
    return std::string(from_text) + '|' + std::string(to_text) + '|' +
           std::to_string(from.inst) + ':' + std::to_string(from.port) + '>' +
           std::to_string(to.inst) + ':' + std::to_string(to.port);
}

void test_request_reader(const Architecture& architecture,
                         const std::filesystem::path& directory) {
    const auto file = directory / "requests.csv";
    write_file(file,
               "\xEF\xBB\xBF"
               "From,To\r\n"
               "SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]\r\n"
               "\r\n"
               "\"SRB_89_372/ZLE[0]\",SRB_114_366/ZSSB[1]\n"
               "SRB_25_119/ZSNA[7],SRB_34_72/ZSNA[7]");
    const auto rows = read_all(file, architecture, 7);
    check(rows.size() == 3, "reader skips blank lines and reads last line");
    check(rows.size() == 3 &&
              rows[0].starts_with("SRB_18_95/A_FQ0|SRB_38_57/ZDN[7]|"),
          "reader strips CRLF and BOM");
    check(rows.size() == 3 &&
              rows[1].starts_with("SRB_89_372/ZLE[0]|SRB_114_366/ZSSB[1]|"),
          "reader decodes quoted fields");

    // 快路径与通用路径混合：全部端口、随机实例、1～5 位（含前导零）坐标、
    // CRLF、空行、引号字段；各种块大小（含 4 KiB 对齐、可走 O_DIRECT 的
    // 大小）都必须与逐行解析一致。
    std::string large = "From,To\n";
    std::vector<std::string> expected;
    std::mt19937 random(7);
    const auto instances = architecture.instances();
    const auto pin_text = [&](const Instance& instance, PortId port) {
        std::string x = std::to_string(instance.x);
        std::string y = std::to_string(instance.y);
        switch (random() % 8U) {
            case 0:
                x = std::string(3U - std::min<std::size_t>(x.size(), 3U), '0') +
                    x;
                break;
            case 1:
                y = "00" + y;
                break;
            case 2:
                x = std::string(5U - std::min<std::size_t>(x.size(), 5U), '0') +
                    x;
                break;
            default:
                break;
        }
        return "SRB_" + x + '_' + y + '/' + architecture.port(port).name;
    };
    for (int index = 0; index < 300000; ++index) {
        const auto& from = instances[random() % instances.size()];
        const auto& to = instances[random() % instances.size()];
        const std::string from_text = pin_text(
            from, static_cast<PortId>(random() % architecture.port_count()));
        const std::string to_text = pin_text(
            to, static_cast<PortId>(random() % architecture.port_count()));
        const unsigned style = random() % 16U;
        if (style == 0) {
            large += '"' + from_text + "\"," + to_text;
        } else {
            large += from_text + ',' + to_text;
        }
        large += style == 1 ? "\r\n" : "\n";
        if (style == 2) {
            large += "\n";
        }
        expected.push_back(expected_row(architecture, from_text, to_text));
    }
    write_file(file, large);
    // 快路径的两种实现（按 CPU 选用的 AVX2 / BMI2 版本与可移植版本）都要
    // 与逐行解析一致。
    for (const bool simd : {true, false}) {
        for (const std::size_t chunk :
             {std::size_t{4096}, std::size_t{4097}, std::size_t{100000},
              RequestChunkReader::kDefaultChunkBytes}) {
            check(
                read_all(file, architecture, chunk, nullptr, simd) == expected,
                "reader matches line-by-line parsing for chunk size " +
                    std::to_string(chunk) + (simd ? " (simd)" : ""));
        }
    }
    // 解析时分桶：同样的行，按桶存放、keys 还原输入顺序。
    {
        RequestBucketMap map;
        map.fallback = 7;
        for (std::size_t port = 0; port < architecture.port_count(); ++port) {
            map.from_bucket.push_back(static_cast<std::uint16_t>(port % 8U));
            map.to_covered.push_back(port % 3U != 0U ? 1U : 0U);
        }
        for (const bool simd : {true, false}) {
            for (const std::size_t chunk :
                 {std::size_t{4097}, RequestChunkReader::kDefaultChunkBytes}) {
                check(
                    read_all(file, architecture, chunk, &map, simd) == expected,
                    "bucketed reader matches line-by-line parsing for "
                    "chunk size " +
                        std::to_string(chunk) + (simd ? " (simd)" : ""));
            }
        }
        // 到达子桶：一半未覆盖的 To 端口按到达端口分到 from_bucket + 8。
        map.arrival_offset = 8;
        for (std::size_t port = 0; port < architecture.port_count(); ++port) {
            map.to_arrival.push_back(port % 2U == 0U ? 1U : 0U);
        }
        for (const bool simd : {true, false}) {
            check(read_all(file, architecture, 4097, &map, simd) == expected,
                  std::string("bucketed reader with arrival buckets matches "
                              "line-by-line parsing") +
                      (simd ? " (simd)" : ""));
        }
        map.arrival_offset = 9;
        check(error_of([&] {
                  RequestChunkReader reader(file, architecture);
                  reader.set_buckets(map);
              }).find("bucket map") != std::string::npos,
              "reader rejects an arrival offset other than fallback + 1");
        map.arrival_offset = 8;
        map.from_bucket[0] = 8;
        check(error_of([&] {
                  RequestChunkReader reader(file, architecture);
                  reader.set_buckets(map);
              }).find("bucket map") != std::string::npos,
              "reader rejects a bucket beyond the fallback");
    }

    // 64 字节附近的行长（AVX2 快路径一次只看 64 字节）：前导零补到行长
    // 63 / 64 / 65 字节（不含换行），与规范行相邻，LF 与 CRLF 两种行尾。
    {
        std::string text = "From,To\n";
        std::vector<std::string> want;
        for (const std::size_t length : {63U, 64U, 65U}) {
            for (const char* ending : {"\n", "\r\n"}) {
                const std::string from_text =
                    "SRB_" + std::string(length - 32U, '0') + "18_95/A_FQ0";
                text += from_text + ",SRB_38_57/ZDN[7]" + ending +
                        "SRB_114_366/ZSSB[1],SRB_114_366/ZSSB[1]" + ending;
                want.push_back(
                    expected_row(architecture, from_text, "SRB_38_57/ZDN[7]"));
                want.push_back(expected_row(architecture, "SRB_114_366/ZSSB[1]",
                                            "SRB_114_366/ZSSB[1]"));
            }
        }
        write_file(file, text);
        for (const bool simd : {true, false}) {
            check(read_all(file, architecture, 4096, nullptr, simd) == want,
                  std::string("reader handles lines around 64 bytes") +
                      (simd ? " (simd)" : ""));
        }
    }

    // 远长于块的行（极多前导零，仍是合法 pin）：缓冲区扩容，写出解码文本。
    const std::string zeros(20000, '0');
    write_file(file, "From,To\nSRB_" + zeros +
                         "18_95/A_FQ0,SRB_38_57/ZDN[7]\n"
                         "SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]\n");
    const auto long_rows = read_all(file, architecture, 4096);
    check(long_rows.size() == 2 &&
              long_rows[0] == expected_row(architecture,
                                           "SRB_" + zeros + "18_95/A_FQ0",
                                           "SRB_38_57/ZDN[7]") &&
              long_rows[1] == expected_row(architecture, "SRB_18_95/A_FQ0",
                                           "SRB_38_57/ZDN[7]"),
          "reader grows its buffer for lines longer than a chunk");

    write_file(file, "From,To\n");
    check(read_all(file, architecture, 4096).empty(),
          "header-only request file has no rows");
    write_file(file, "");
    check(error_of([&] {
              RequestChunkReader reader(file, architecture);
          }).find("requests.csv:1: CSV file is empty") != std::string::npos,
          "reader rejects an empty file");
    write_file(file, "From,To,delay\nSRB_18_95/A_FQ0,SRB_38_57/ZDN[7],1\n");
    check(error_of([&] {
              RequestChunkReader reader(file, architecture);
          }).find("expected CSV header From,To") != std::string::npos,
          "reader rejects non-request header");
    write_file(file, "From,To\nSRB_18_95/A_FQ0,SRB_38_57/ZDN[7]\nbad,row\n");
    check(error_of([&] {
              (void)read_all(file, architecture, 8);
          }).find("requests.csv:3: invalid pin 'bad'") != std::string::npos,
          "reader reports the failing line number");
    write_file(file, "From,To\nSRB_18_95/A_FQ0,SRB_38_57/ZDN[7],x\n");
    check(error_of([&] {
              (void)read_all(file, architecture, 8);
          }).find("expected 2 fields, found 3") != std::string::npos,
          "reader rejects extra fields");
    // 快路径拒绝的行由原逻辑给出原来的报错（含行号）。
    const std::vector<std::pair<std::string, std::string>> errors = {
        {"SRB_0_0/A_FQ0,SRB_38_57/ZDN[7]", ":2: pin refers to a Gap Block"},
        {"SRB_120_1/A_FQ0,SRB_38_57/ZDN[7]", ":2: pin coordinate is outside"},
        {"SRB_18_95/A_FQ0,SRB_38_57/NOPE", ":2: unknown port"},
        {"SRB_18_95/A_FQ0,SRB_38_57/ZDN[7] ", ":2: unknown port"},
        {"SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]\r\r", ":2: unknown port"},
        {"\"SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]", ":2: unterminated quoted"},
        // 端口名正好 8 / 9 字节（没有这样的端口）、To 端口名里有逗号。
        {"SRB_18_95/A_FQ0XYZ,SRB_38_57/ZDN[7]", ":2: unknown port"},
        {"SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]XY", ":2: unknown port"},
        {"SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]XYZ", ":2: unknown port"},
        {"SRB_18_95/A_FQ0,SRB_38_57/ZD,N[7]", "expected 2 fields, found 3"},
    };
    for (const bool simd : {true, false}) {
        for (const auto& [line, message] : errors) {
            write_file(file, "From,To\n" + line + "\n");
            check(error_of([&] {
                      (void)read_all(file, architecture, 4096, nullptr, simd);
                  }).find(message) != std::string::npos,
                  "reader error for '" + line + "'" + (simd ? " (simd)" : ""));
        }
    }
}

void test_result_writer(const Architecture& architecture,
                        const std::filesystem::path& directory) {
    const auto request = directory / "writer_requests.csv";
    write_file(request,
               "From,To\n"
               "SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]\n"
               "\"SRB_89_372/ZLE[0]\",SRB_114_366/ZSSB[1]\n"
               "SRB_00025_119/ZSNA[7],SRB_34_72/ZSNA[7]\n");
    const std::vector<TotalDelay> values = {
        0U,    9U,     10U,    99U,    100U,    999U,       1000U,
        9999U, 10000U, 65535U, 99999U, 100000U, 4294967295U};
    std::string expected = "From,To,Delay\n";
    const char* const texts[] = {"SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]",
                                 "SRB_89_372/ZLE[0],SRB_114_366/ZSSB[1]",
                                 "SRB_00025_119/ZSNA[7],SRB_34_72/ZSNA[7]"};
    for (const bool direct : {true, false}) {
        for (const TotalDelay value : values) {
            const auto output = directory / "writer_result.csv";
            {
                RequestChunkReader reader(request, architecture);
                RequestChunk chunk;
                ResultCsvWriter writer(output, direct);
                writer.write_header();
                while (reader.next_chunk(chunk)) {
                    const std::vector<TotalDelay> delays(chunk.rows, value);
                    writer.write_chunk(chunk, delays);
                }
                writer.close();
            }
            std::string want = expected;
            for (const char* text : texts) {
                want += std::string(text) + ',' + std::to_string(value) + '\n';
            }
            const std::vector<std::uint8_t> bytes = read_file(output);
            check(std::string(bytes.begin(), bytes.end()) == want,
                  "writer formats delay " + std::to_string(value) +
                      (direct ? " (direct)" : " (buffered)"));
        }
    }

    // 0..10049 的每个延时（四位以内无分支格式化与五位的分界）与
    // std::to_chars 相同。
    {
        std::string sweep = "From,To\n";
        std::string want = "From,To,Delay\n";
        std::vector<TotalDelay> delays;
        for (TotalDelay value = 0; value < 10050U; ++value) {
            sweep += std::string(texts[value % 3U]) + '\n';
            char digits[16];
            const auto result =
                std::to_chars(digits, digits + sizeof(digits), value);
            want += std::string(texts[value % 3U]) + ',' +
                    std::string(digits, result.ptr) + '\n';
            delays.push_back(value);
        }
        write_file(request, sweep);
        const auto output = directory / "writer_sweep.csv";
        {
            RequestChunkReader reader(request, architecture);
            RequestChunk chunk;
            ResultCsvWriter writer(output);
            writer.write_header();
            std::size_t done = 0;
            while (reader.next_chunk(chunk)) {
                writer.write_chunk(chunk,
                                   std::span(delays).subspan(done, chunk.rows));
                done += chunk.rows;
            }
            writer.close();
        }
        const std::vector<std::uint8_t> bytes = read_file(output);
        check(std::string(bytes.begin(), bytes.end()) == want,
              "writer formats every delay below 10050 like std::to_chars");
    }

    // 多次刷新缓冲（> 8 MiB）且总长不是 4 KiB 的整数倍。
    std::string large = "From,To\n";
    std::string want = "From,To,Delay\n";
    std::mt19937 random(13);
    const auto instances = architecture.instances();
    std::vector<TotalDelay> delays;
    for (int index = 0; index < 400000; ++index) {
        const std::string line =
            instances[random() % instances.size()].name + "/ZLE[0]," +
            instances[random() % instances.size()].name + "/A_H5";
        const auto delay = static_cast<TotalDelay>(random() % 30000U);
        large += line + '\n';
        want += line + ',' + std::to_string(delay) + '\n';
        delays.push_back(delay);
    }
    // 末行不带换行符；总长恰为 4 KiB 整数倍时再加一行，保证走尾部路径。
    const std::string last = "SRB_18_95/A_FQ0,SRB_38_57/ZDN[7]";
    if ((want.size() + last.size() + 3U) % 4096U == 0U) {
        large += last + '\n';
        want += last + ",7\n";
        delays.push_back(7);
    }
    large += last;
    want += last + ",7\n";
    delays.push_back(7);
    write_file(request, large);
    const auto output = directory / "writer_large.csv";
    {
        RequestChunkReader reader(request, architecture, 1U << 20U);
        RequestChunk chunk;
        ResultCsvWriter writer(output);
        writer.write_header();
        std::size_t done = 0;
        while (reader.next_chunk(chunk)) {
            writer.write_chunk(chunk,
                               std::span(delays).subspan(done, chunk.rows));
            done += chunk.rows;
        }
        writer.close();
        check(done == delays.size(), "large request file row count");
    }
    const std::vector<std::uint8_t> bytes = read_file(output);
    check(bytes.size() % 4096U != 0U &&
              std::string(bytes.begin(), bytes.end()) == want,
          "writer output matches after many flushes");
}

void test_pin_parsing(const Architecture& architecture) {
    const Node node = architecture.parse_pin("SRB_18_95/A_FQ0");
    check(architecture.format_pin(node) == "SRB_18_95/A_FQ0",
          "fast pin path round-trips");
    check(architecture.parse_pin("SRB_018_095/A_FQ0") == node,
          "leading zeros match the checked parser");
    const std::vector<std::pair<std::string, std::string>> errors = {
        {"SRB_18_95", "invalid pin"},
        {"SRB_18_95/A_FQ0/x", "invalid pin"},
        {"SRB_18/A_FQ0", "invalid pin"},
        {"SRB_18_95_1/A_FQ0", "invalid pin"},
        {"SRB_999999_1/A_FQ0", "invalid pin"},
        {"SRB_120_1/A_FQ0", "outside the grid"},
        {"SRB_0_0/A_FQ0", "Gap Block"},
        {"SRB_18_95/NO_SUCH_PORT", "unknown port"},
        {"SRB_18_95/", "invalid pin"},
    };
    for (const auto& [pin, message] : errors) {
        check(error_of([&] {
                  (void)architecture.parse_pin(pin);
              }).find(message) != std::string::npos,
              "pin error for " + pin);
    }
}

void test_embedded_frame(const Architecture& architecture,
                         const std::filesystem::path& frame_path,
                         const std::vector<std::uint8_t>& raw) {
    std::vector<std::uint8_t> frame = read_file(frame_path);
    // 帧头描述符第 2 位是内容校验标志：帧里不带（解压时不必对载荷求和），
    // 帧之后是记录压缩帧校验和的可跳过帧。
    check(frame.size() > 4 && (frame[4] & 0x04U) == 0U,
          "embedded zstd frame omits the content checksum");
    check(frame.size() > kImageChecksumBytes &&
              frame[frame.size() - kImageChecksumBytes] ==
                  (kImageChecksumMagic & 0xFFU),
          "embedded image ends with the frame checksum");
    {
        std::vector<std::uint8_t> sealed = frame;
        sealed.back() ^= 0x01U;
        check(error_of([&] {
                  (void)decompress_image(sealed, "lookahead");
              }).find("checksum failed") != std::string::npos,
              "embedded image with a wrong frame checksum is rejected");
        sealed.resize(sealed.size() - kImageChecksumBytes);
        check(error_of([&] {
                  (void)decompress_image(sealed, "lookahead");
              }).find("no frame checksum") != std::string::npos,
              "embedded image without a frame checksum is rejected");
    }
    const ImageBuffer image = decompress_image(frame, "lookahead");
    check(image.bytes().size() == raw.size() &&
              std::equal(raw.begin(), raw.end(), image.bytes().begin()),
          "zstd frame decompresses to the raw image");
    check(reinterpret_cast<std::uintptr_t>(image.bytes().data()) %
                  (std::uintptr_t{1} << 21U) ==
              0,
          "decompressed image is 2 MiB aligned");
    // 损坏的帧被帧校验和拦下，不会被解压使用。
    frame[frame.size() / 2] ^= 0x5AU;
    check(!error_of([&] {
               const ImageBuffer corrupted =
                   decompress_image(frame, "lookahead");
               const MapLookahead lookahead(corrupted.bytes(), architecture);
           }).empty(),
          "corrupted zstd frame is rejected before use");
    check(!error_of([&] {
               (void)decompress_image(std::span(frame).first(8), "lookahead");
           }).empty(),
          "truncated zstd frame is rejected");
}

// estimate 加载嵌入镜像（帧校验和已核对）时跳过载荷校验和与指纹重算：结果
// 与完整校验的加载相同；头里的校验和损坏时完整校验报错，信任加载照常。
void test_trusted_images(const Architecture& architecture,
                         std::span<const std::uint8_t> architecture_image,
                         std::span<const std::uint8_t> lookahead_image) {
    const ArchitectureLoadOptions trusted{.build_reverse_graph = false,
                                          .verify_payload = false};
    const Architecture loaded = Architecture::load(architecture_image, trusted);
    check(loaded.fingerprint() == architecture.fingerprint() &&
              loaded.instance_count() == architecture.instance_count() &&
              loaded.port_count() == architecture.port_count(),
          "trusted architecture load keeps the fingerprint");
    constexpr std::size_t kPayloadChecksumOffset = 64;  // 两种镜像头相同
    std::vector<std::uint8_t> changed(architecture_image.begin(),
                                      architecture_image.end());
    changed[kPayloadChecksumOffset] ^= 1U;
    check(error_of([&] {
              (void)Architecture::load(std::span<const std::uint8_t>(changed));
          }).find("checksum") != std::string::npos,
          "architecture payload checksum is verified by default");
    check(error_of([&] {
              (void)Architecture::load(std::span<const std::uint8_t>(changed),
                                       trusted);
          }).empty(),
          "trusted architecture load skips the payload checksum");
    std::vector<std::uint8_t> lookahead(lookahead_image.begin(),
                                        lookahead_image.end());
    lookahead[kPayloadChecksumOffset] ^= 1U;
    check(error_of([&] {
              const MapLookahead model(lookahead, architecture);
          }).find("checksum") != std::string::npos,
          "lookahead payload checksum is verified by default");
    check(error_of([&] {
              const MapLookahead model(lookahead, loaded, true, false);
          }).empty(),
          "trusted lookahead load skips the payload checksum");
}

void test_planes(const Architecture& architecture,
                 std::span<const std::uint8_t> image) {
    // 关闭第一跳展开后，平面路径必须与逐线公式逐值一致。
    const MapLookahead lookahead(image, architecture, false);
    std::mt19937 random(11);
    const auto instances = architecture.instances();
    int compared = 0;
    for (int attempt = 0; attempt < 20000; ++attempt) {
        const Node from{
            instances[random() % instances.size()].id,
            static_cast<PortId>(random() % architecture.port_count())};
        const Node to{
            instances[random() % instances.size()].id,
            static_cast<PortId>(random() % architecture.port_count())};
        const int dx = static_cast<int>(architecture.x_of(to.inst)) -
                       architecture.x_of(from.inst);
        const int dy = static_cast<int>(architecture.y_of(to.inst)) -
                       architecture.y_of(from.inst);
        if (short_lookahead_range(dx, dy) ||
            lookahead.target_cost(to.port) == kMissingLookahead) {
            continue;
        }
        std::uint32_t best = 0xFFFFFFFFU;
        for (std::size_t wire = 0; wire < lookahead.wire_count(); ++wire) {
            const std::uint16_t cost = lookahead.source_cost(from.port, wire);
            const std::uint16_t body = lookahead.wire_cost(wire, dx, dy);
            if (cost != kMissingLookahead && body != kMissingLookahead) {
                best =
                    std::min<std::uint32_t>(best, std::uint32_t{cost} + body);
            }
        }
        const TotalDelay profile =
            best == 0xFFFFFFFFU ? 0U : best + lookahead.target_cost(to.port);
        const TotalDelay expected = profile + architecture.line_delay(from, to);
        check(lookahead.estimate_base(architecture, from, to) == expected,
              "source plane equals per-wire minimum");
        ++compared;
    }
    check(compared > 1000, "plane comparison covered enough queries");
}

// 随机请求（全部端口与实例）加上同一实例、同一 pin 的行。
std::vector<RequestEndpoints> random_requests(const Architecture& architecture,
                                              std::mt19937& random,
                                              std::size_t count) {
    const auto instances = architecture.instances();
    std::vector<RequestEndpoints> requests;
    for (std::size_t index = 0; index < count; ++index) {
        const Instance& from = instances[random() % instances.size()];
        const Instance& to =
            index % 50U == 0U ? from : instances[random() % instances.size()];
        const auto from_port =
            static_cast<PortId>(random() % architecture.port_count());
        const auto to_port =
            index % 100U == 0U
                ? from_port
                : static_cast<PortId>(random() % architecture.port_count());
        requests.push_back({from.x, from.y, to.x, to.y, from_port, to_port});
    }
    return requests;
}

// estimate_batch 与 estimate_buckets（按 request_buckets 分好桶）都必须与
// 逐行 estimate_delay 逐值相同（工作区跨批复用）。
bool batch_matches(const Architecture& architecture,
                   const MapLookahead& lookahead,
                   const std::vector<RequestEndpoints>& requests) {
    EstimateScratch scratch;
    const RequestBucketMap map = lookahead.request_buckets();
    bool same = true;
    for (const std::size_t split : {requests.size() / 3U, requests.size()}) {
        const std::span<const RequestEndpoints> part =
            std::span(requests).first(split);
        std::vector<TotalDelay> delays(part.size());
        std::vector<TotalDelay> bucketed(part.size());
        lookahead.estimate_batch(architecture, part, delays, scratch);
        std::vector<RequestBucket> buckets(map.bucket_count());
        std::vector<std::uint16_t> keys;
        for (const RequestEndpoints& request : part) {
            keys.push_back(map.bucket(request.from_port, request.to_port));
            buckets[keys.back()].push_back(request);
        }
        lookahead.estimate_buckets(architecture, buckets, keys, bucketed,
                                   scratch);
        for (std::size_t index = 0; index < part.size(); ++index) {
            const RequestEndpoints& request = part[index];
            const Node from{
                architecture.instance_at(request.from_x, request.from_y),
                request.from_port};
            const Node to{architecture.instance_at(request.to_x, request.to_y),
                          request.to_port};
            const TotalDelay expected =
                lookahead.estimate_delay(architecture, from, to);
            same = same && delays[index] == expected &&
                   bucketed[index] == expected;
        }
    }
    return same;
}

void test_irregular_first_hops(const Architecture& architecture,
                               std::span<const std::uint8_t> image) {
    const MapLookahead lookahead(image, architecture);
    const auto nets = architecture.nets();
    bool same = true;
    std::size_t irregular = 0;
    for (const Instance& instance : architecture.instances()) {
        for (std::size_t wire = 0; wire < nets.size(); ++wire) {
            GraphEdge net;
            const bool nominal = architecture.resolved_net(
                                     {instance.id, nets[wire].from}, net) &&
                                 architecture.x_of(net.to.inst) ==
                                     instance.x + nets[wire].delta_x &&
                                 architecture.y_of(net.to.inst) ==
                                     instance.y + nets[wire].delta_y;
            irregular += nominal ? 0U : 1U;
            same = same && lookahead.irregular_first_hop(
                               instance.x, instance.y,
                               static_cast<std::uint16_t>(wire)) == !nominal;
        }
    }
    check(same && irregular > 0, "grouped irregular first hops are exact");
}

void test_profile_batch(const Architecture& architecture,
                        std::span<const std::uint8_t> image) {
    const MapLookahead lookahead(image, architecture);
    std::mt19937 random(17);
    check(batch_matches(architecture, lookahead,
                        random_requests(architecture, random, 20000)),
          "profile batch estimate equals per-row estimate");
}

void test_exact_paths(const Architecture& architecture,
                      std::span<const std::uint8_t> image,
                      const std::filesystem::path& check_csv) {
    QueryCsvReader reader(check_csv, architecture);
    QueryRecord record;
    check(reader.next(record), "check CSV has a row");
    SingleSourceDijkstra search(architecture);
    search.run(record.from);
    check(search.distance(record.to) == *record.expected_delay,
          "single-source distance matches the check file");

    // 被迫源端口的第一跳展开（目标在短程半径之外）。
    const MapLookahead lookahead(image, architecture);
    const MapLookahead monotone(image, architecture, false);
    const Node target = architecture.parse_pin("SRB_20_300/A_H5");

    // Block 改变了落点：精确走已解析 Net，再从落点估计。
    const Node crossing = architecture.parse_pin("SRB_74_522/ZDE[7]");
    const auto crossing_net = architecture.outgoing_net(crossing);
    check(crossing_net.has_value() &&
              architecture.x_of(crossing_net->to.inst) > 89,
          "Block-crossing Net lands beyond the Block");
    if (crossing_net) {
        check(lookahead.estimate_base(architecture, crossing, target) ==
                  crossing_net->delay +
                      lookahead.estimate_base(architecture, crossing_net->to,
                                              target),
              "irregular first Net is unrolled exactly");
    }

    // 名义 Net（向东）而目标在西侧：单调 Line 换成经落点折回的 Line。
    const Node nominal = architecture.parse_pin("SRB_40_270/ZLE[0]");
    const auto nominal_net = architecture.outgoing_net(nominal);
    check(nominal_net.has_value(), "nominal forced source has a Net");
    if (nominal_net) {
        const Node landing{nominal_net->to.inst, target.port};
        const TotalDelay penalty = architecture.line_delay(nominal, landing) +
                                   architecture.line_delay(landing, target) -
                                   architecture.line_delay(nominal, target);
        check(penalty > 0, "westward target crosses Gap Lines twice");
        check(
            lookahead.estimate_base(architecture, nominal, target) ==
                monotone.estimate_base(architecture, nominal, target) + penalty,
            "nominal first Net adds the back-crossing Line penalty");
    }
}

void test_plane_rows_and_checksum() {
    std::mt19937 random(5);
    constexpr std::size_t kRows = 40;
    constexpr std::size_t kWidth = 7;
    for (const std::size_t center : {0U, 3U, 20U, 39U}) {
        std::vector<std::uint16_t> raw(kRows * kWidth);
        for (std::uint16_t& value : raw) {
            value = static_cast<std::uint16_t>(random());
        }
        std::vector<std::uint16_t> coded = raw;
        encode_plane_rows(coded, kWidth, kRows, center, kPlaneRowLag);
        check(coded != raw, "row delta changes rows far from the center");
        decode_plane_rows(coded, kWidth, kRows, center, kPlaneRowLag);
        check(coded == raw, "row delta decodes to the original plane");
    }
    std::vector<std::uint8_t> bytes(1001, 7);
    const std::uint64_t original = lookahead_checksum(bytes);
    bool detected = true;
    for (const std::size_t index : {0U, 31U, 32U, 500U, 1000U}) {
        bytes[index] ^= 1U;
        detected = detected && lookahead_checksum(bytes) != original;
        bytes[index] ^= 1U;
    }
    check(detected, "checksum detects single-bit corruption");
}

// 源点居中、(2R+1)^2 窗口内端口图的精确 Dijkstra（Net 无固有延时，没有
// Line / Block / 边界），作为 TI 近场的独立参照。
std::vector<std::uint32_t> window_distances(const Architecture& architecture,
                                            PortId source, int radius) {
    const auto side = static_cast<std::size_t>(2 * radius + 1);
    const std::size_t ports = architecture.port_count();
    const auto index = [&](int x, int y, PortId port) {
        return (static_cast<std::size_t>(y) * side +
                static_cast<std::size_t>(x)) *
                   ports +
               port;
    };
    std::vector<std::uint32_t> distance(side * side * ports, 0xFFFFFFFFU);
    using Entry = std::pair<std::uint32_t, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<>> queue;
    const auto relax = [&](std::size_t state, std::uint32_t cost) {
        if (cost < distance[state]) {
            distance[state] = cost;
            queue.emplace(cost, state);
        }
    };
    relax(index(radius, radius, source), 0);
    while (!queue.empty()) {
        const auto [cost, state] = queue.top();
        queue.pop();
        if (cost != distance[state]) {
            continue;
        }
        const auto port = static_cast<PortId>(state % ports);
        const std::size_t cell = state / ports;
        const int x = static_cast<int>(cell % side);
        const int y = static_cast<int>(cell / side);
        for (const auto& arc : architecture.outgoing_arcs(port)) {
            relax(index(x, y, arc.to), cost + arc.delay);
        }
        if (const auto wire = architecture.net_index(port)) {
            const NetTemplate& net = architecture.nets()[*wire];
            const int next_x = x + net.delta_x;
            const int next_y = y + net.delta_y;
            if (next_x >= 0 && next_y >= 0 &&
                static_cast<std::size_t>(next_x) < side &&
                static_cast<std::size_t>(next_y) < side) {
                relax(index(next_x, next_y, net.to), cost);
            }
        }
    }
    return distance;
}

double row_score(double estimate, double truth) {
    return 100.0 * (1.0 - std::tanh(4.0 * std::abs(estimate - truth) / truth));
}

void test_ti_tables(const Architecture& architecture,
                    std::span<const std::uint8_t> lookahead_image,
                    const std::filesystem::path& check_csv,
                    const std::filesystem::path& ti_path) {
    std::vector<std::uint8_t> image = read_file(ti_path);
    // 构造函数在解码前完成全部校验，失败时镜像保持原样。
    const auto load_error = [&](std::span<std::uint8_t> bytes) {
        return error_of([&] { const TiTables tables(bytes, architecture); });
    };
    const std::size_t middle =
        kTiHeaderBytes + (image.size() - kTiHeaderBytes) / 2U;
    image[middle] ^= 0x10U;
    check(load_error(image).find("checksum") != std::string::npos,
          "corrupted TI payload is rejected");
    image[middle] ^= 0x10U;
    image[8] ^= 0x01U;
    check(load_error(image).find("version") != std::string::npos,
          "TI format version mismatch is rejected");
    image[8] ^= 0x01U;
    image[80] ^= 0x01U;
    check(load_error(image).find("fingerprint") != std::string::npos,
          "TI fingerprint mismatch is rejected");
    image[80] ^= 0x01U;
    // v4 的带分界（头 112 起）：第一个分界不大于 exact_x 时拒绝。
    {
        const TiMetadata metadata = parse_ti_header(image);
        TiMetadata changed = metadata;
        changed.x_band_count = 1;
        changed.x_bands = {static_cast<std::uint16_t>(metadata.exact_x)};
        std::vector<std::uint8_t> copy = image;
        const std::vector<std::uint8_t> header = serialize_ti_header(changed);
        std::copy(header.begin(), header.end(), copy.begin());
        check(load_error(copy).find("dimensions") != std::string::npos,
              "TI band limit not above exact_x is rejected");
    }
    check(load_error(std::span(image).first(image.size() - 2U))
                  .find("payload size") != std::string::npos,
          "truncated TI payload is rejected");
    // 表描述损坏（校验和照常）：残差基表指向自己、From 端口引用不存在的
    // 偏移表，都必须在解码前报错。
    {
        const TiMetadata metadata = parse_ti_header(image);
        const TiLayout layout = ti_layout(metadata);
        const auto corrupt = [&](std::size_t offset, std::uint16_t value) {
            std::vector<std::uint8_t> copy = image;
            copy[kTiHeaderBytes + offset] =
                static_cast<std::uint8_t>(value & 0xFFU);
            copy[kTiHeaderBytes + offset + 1U] =
                static_cast<std::uint8_t>(value >> 8U);
            TiMetadata changed = metadata;
            changed.payload_checksum = lookahead_checksum(
                std::span<const std::uint8_t>(copy).subspan(kTiHeaderBytes));
            const std::vector<std::uint8_t> header =
                serialize_ti_header(changed);
            std::copy(header.begin(), header.end(), copy.begin());
            return load_error(copy);
        };
        check(corrupt(layout.plane_tables + 2U, 0U).find("plane table") !=
                  std::string::npos,
              "TI residual base pointing to itself is rejected");
        check(corrupt(layout.sources + 6U,
                      static_cast<std::uint16_t>(metadata.offset_count))
                      .find("From port") != std::string::npos,
              "TI From port with a missing offset table is rejected");
    }

    // 运行期解码（原地还原）与离线库（ti_image.hpp）逐值一致：每个 From
    // 端口在若干远场位移上的平面记录与偏移记录。
    {
        const TiImage reference = TiImage::read(ti_path);
        std::vector<std::uint8_t> copy = image;
        const TiTables decoded(copy, architecture);
        const TiMetadata& metadata = reference.metadata();
        const TiLayout& layout = reference.layout();
        const std::vector<std::uint16_t> bins = reference.distance_bins();
        const std::vector<std::uint16_t> cell_map = ti_cell_map(metadata, bins);
        const int max_x = static_cast<int>(metadata.grid_width) - 1;
        const int max_y = static_cast<int>(metadata.grid_height) - 1;
        std::mt19937 random(29);
        std::vector<std::pair<int, int>> shifts;
        const auto span_x = static_cast<unsigned>(2 * max_x + 1);
        const auto span_y = static_cast<unsigned>(2 * max_y + 1);
        while (shifts.size() < 40U) {
            const int dx = static_cast<int>(random() % span_x) - max_x;
            const int dy = static_cast<int>(random() % span_y) - max_y;
            if (!ti_near(dx, dy)) {
                shifts.emplace_back(dx, dy);
            }
        }
        const PortId any_to = [&] {
            for (std::size_t port = 0; port < architecture.port_count();
                 ++port) {
                if (decoded.to_index(static_cast<PortId>(port)) !=
                    TiTables::kNoIndex) {
                    return static_cast<PortId>(port);
                }
            }
            return PortId{0};
        }();
        bool same = true;
        std::size_t compared = 0;
        for (const TiSource& source : reference.sources()) {
            std::vector<std::uint16_t> plane =
                reference.plane_values(source.plane);
            decode_plane_rows(plane, layout.plane_width * kTiGroupCount,
                              layout.plane_height,
                              static_cast<std::size_t>(max_y), kPlaneRowLag);
            const std::vector<std::uint8_t> offsets =
                reference.offset_rows(source.offset);
            const std::uint16_t from = decoded.from_index(source.port);
            same = same && from != TiTables::kNoIndex;
            for (const auto& [dx, dy] : shifts) {
                if (from == TiTables::kNoIndex) {
                    break;
                }
                const TiProbe probe = decoded.probe(from, any_to, dx, dy);
                const std::size_t position =
                    static_cast<std::size_t>(dy + max_y) * layout.plane_width +
                    static_cast<std::size_t>(dx + max_x);
                const std::size_t cell =
                    cell_map[ti_raw_cell(dx, dy, metadata, bins)];
                const auto* const record =
                    static_cast<const std::uint8_t*>(probe.values);
                same =
                    same && probe.plane_rotation == source.plane_rotation &&
                    probe.offset_rotation == source.offset_rotation &&
                    std::equal(probe.record, probe.record + kTiGroupCount,
                               plane.begin() + static_cast<std::ptrdiff_t>(
                                                   position * kTiGroupCount));
                for (std::size_t slot = 0; slot < kTiSlots; ++slot) {
                    same =
                        same && record[slot] ==
                                    offsets[slot * metadata.cell_count + cell];
                }
                ++compared;
            }
        }
        check(same && compared >= 40U * metadata.source_count,
              "TI runtime decoding equals the offline image library");
    }

    const TiTables tables(image, architecture);

    // 偏移差分的预测单元必须先于本单元还原（编号更小），且都是远场单元。
    {
        const TiMetadata& metadata = tables.metadata();
        const TiLayout layout = ti_layout(metadata);
        const auto* const bins = reinterpret_cast<const std::uint16_t*>(
            image.data() + kTiHeaderBytes + layout.distance_bin);
        const std::vector<std::uint16_t> cell_map =
            ti_cell_map(metadata, {bins, ti_distance_span(metadata)});
        const TiPredictors predictors =
            ti_offset_predictors(metadata, cell_map);
        bool ordered = predictors.y.size() == metadata.cell_count &&
                       predictors.bin.size() == metadata.cell_count;
        for (std::size_t cell = 0; ordered && cell < metadata.cell_count;
             ++cell) {
            ordered = (predictors.y[cell] == kTiNoCell ||
                       predictors.y[cell] < cell) &&
                      (predictors.bin[cell] == kTiNoCell ||
                       predictors.bin[cell] < cell);
        }
        check(ordered, "TI offset predictors precede their cells");
    }

    // 偏移按 To 端口集合规范化（TiImage::canonicalize_offsets）：ports=all
    // 的镜像是全部有 Arc 入边的端口（288 个，含 ZQ*），旧镜像是公开答案的
    // 256 个；只有它们是 TI To 端口，check.csv 的 To 端口都在其中。线末端
    // I* 不是 TI To 端口（归约到驱动端，见 arrival_estimate）。
    {
        const std::vector<std::uint16_t> local =
            local_arc_distances(architecture);
        const std::size_t ports = architecture.port_count();
        bool arrives_all = true;
        std::size_t reachable = 0;
        std::size_t to_ports = 0;
        for (std::size_t port = 0; port < ports; ++port) {
            bool arrives = false;
            for (const NetTemplate& net : architecture.nets()) {
                arrives =
                    arrives ||
                    local[static_cast<std::size_t>(net.to) * ports + port] !=
                        kMissingLookahead;
            }
            reachable += arrives ? 1U : 0U;
            const bool queryable = tables.to_index(static_cast<PortId>(port)) !=
                                   TiTables::kNoIndex;
            to_ports += queryable ? 1U : 0U;
            arrives_all = arrives_all && (!queryable || arrives);
        }
        check(arrives_all && to_ports >= 250U && to_ports < reachable,
              "TI To ports are the canonical ports reached by a wire");
        QueryCsvReader reader(check_csv, architecture);
        QueryRecord record;
        bool listed = true;
        while (reader.next(record)) {
            listed =
                listed && tables.to_index(record.to.port) != TiTables::kNoIndex;
        }
        check(listed, "check.csv To ports are TI To ports");
        check(tables.to_index(
                  architecture.parse_pin("SRB_40_270/ISEA[0]").port) ==
                  TiTables::kNoIndex,
              "a wire end port I* is not a TI To port");
    }

    // 近场逐格精确：任何 To 端口的 TI 代价都等于端口图精确最短路。
    constexpr int kRadius = 40;
    const auto side = static_cast<std::size_t>(2 * kRadius + 1);
    // 残差双胞胎（ZSEB[0] 存成对 ZSEA[0] 的残差）、公开答案之外的同类端口
    // （ZDW[6]、S_AQ0）的近场同样精确。
    for (const char* pin :
         {"SRB_40_270/ZLE[0]", "SRB_18_95/A_FQ0", "SRB_40_270/ZSEB[0]",
          "SRB_40_270/ZDW[6]", "SRB_100_60/S_AQ0"}) {
        const PortId port = architecture.parse_pin(pin).port;
        const std::uint16_t from = tables.from_index(port);
        check(from != TiTables::kNoIndex, "candidate From port has TI tables");
        if (from == TiTables::kNoIndex) {
            continue;
        }
        const std::vector<std::uint32_t> reference =
            window_distances(architecture, port, kRadius);
        bool same = true;
        int compared = 0;
        for (std::size_t target = 0; target < architecture.port_count();
             ++target) {
            const std::uint16_t to =
                tables.to_index(static_cast<PortId>(target));
            if (to == TiTables::kNoIndex) {
                continue;
            }
            for (int dy = -kTiNearRadius; dy <= kTiNearRadius; ++dy) {
                for (int dx = -kTiNearRadius; dx <= kTiNearRadius; ++dx) {
                    // 源 SRB 内（dx = dy = 0）由局部表处理。
                    if (dx == 0 && dy == 0) {
                        continue;
                    }
                    const std::uint32_t exact =
                        reference[(static_cast<std::size_t>(kRadius + dy) *
                                       side +
                                   static_cast<std::size_t>(kRadius + dx)) *
                                      architecture.port_count() +
                                  target];
                    if (exact == 0xFFFFFFFFU) {
                        continue;
                    }
                    same = same && tables.cost(from, to, dx, dy) == exact;
                    ++compared;
                }
            }
        }
        check(same && compared > 10000,
              std::string("TI near field equals exact distances for ") + pin);
    }

    MapLookahead lookahead(lookahead_image, architecture);
    const MapLookahead profile(lookahead_image, architecture);
    lookahead.attach_ti_tables(&tables);
    SingleSourceDijkstra search(architecture);

    // 同一批精确标签上，TI 路径（含第一跳展开与不规则落点）不差于剖面
    // + 校准模型。
    std::mt19937 random(23);
    const auto instances = architecture.instances();
    double ti_total = 0.0;
    double profile_total = 0.0;
    int rows = 0;
    for (const char* pin :
         {"SRB_74_522/ZDE[7]", "SRB_40_270/ZLE[0]", "SRB_18_95/A_FQ0"}) {
        const Node source = architecture.parse_pin(pin);
        search.run(source);
        for (int sample = 0; sample < 3000; ++sample) {
            const Node target{
                instances[random() % instances.size()].id,
                static_cast<PortId>(random() % architecture.port_count())};
            const TotalDelay truth = search.distance(target);
            if (tables.to_index(target.port) == TiTables::kNoIndex ||
                truth == SingleSourceDijkstra::kUnreachable || truth == 0) {
                continue;
            }
            lookahead.prefetch(architecture, source, target);
            ti_total += row_score(
                lookahead.estimate_delay(architecture, source, target), truth);
            profile_total += row_score(
                profile.estimate_delay(architecture, source, target), truth);
            ++rows;
        }
    }
    check(rows > 2000, "TI accuracy check covered enough rows");
    check(ti_total >= profile_total,
          "TI estimate is at least as accurate as the profile model");

    // 公开答案之外的同类端口（自己的表）与借用驱动端表的到达端口
    // （ISEA[0] <- ZSEA[0]、IDW[6] <- ZDW[6]）：必须有 TI 估计，且不差于
    // 剖面 + 校准模型。
    {
        double alias_total = 0.0;
        double fallback_total = 0.0;
        int alias_rows = 0;
        for (const char* pin : {"SRB_30_400/ZSNB[5]", "SRB_100_60/S_AQ0",
                                "SRB_50_300/ISEA[0]", "SRB_50_300/IDW[6]"}) {
            const Node source = architecture.parse_pin(pin);
            const std::uint16_t from = tables.from_index(source.port);
            check(
                from != TiTables::kNoIndex,
                std::string("candidate or arrival port has TI tables: ") + pin);
            search.run(source);
            for (int sample = 0; sample < 2000; ++sample) {
                const Node target{
                    instances[random() % instances.size()].id,
                    static_cast<PortId>(random() % architecture.port_count())};
                const TotalDelay truth = search.distance(target);
                if (tables.to_index(target.port) == TiTables::kNoIndex ||
                    truth == SingleSourceDijkstra::kUnreachable || truth == 0) {
                    continue;
                }
                alias_total += row_score(
                    lookahead.estimate_delay(architecture, source, target),
                    truth);
                fallback_total += row_score(
                    profile.estimate_delay(architecture, source, target),
                    truth);
                ++alias_rows;
            }
        }
        check(alias_rows > 1000 && alias_total >= fallback_total,
              "TI estimate for unseen and arrival From ports is at least as "
              "accurate as the profile model");
    }

    // 只能经 Net 到达的 To 端口 I_w（不是 TI To 端口）：估计为到 Net 起点
    // Z_w 的估计 + Net 延时，Z_w 是 TI To 端口时精度与它相当（原先的剖面
    // 回退约 77 分）。Block 改变落点的 Net 也要算作起点。
    {
        const auto nets = architecture.nets();
        double arrival_total = 0.0;
        int arrival_rows = 0;
        for (const char* pin : {"SRB_74_522/ZDE[7]", "SRB_18_95/A_FQ0",
                                "SRB_50_300/ISEA[0]"}) {
            const Node source = architecture.parse_pin(pin);
            search.run(source);
            for (int sample = 0; sample < 3000; ++sample) {
                const std::size_t wire = random() % nets.size();
                const Node target{instances[random() % instances.size()].id,
                                  nets[wire].to};
                const TotalDelay truth = search.distance(target);
                check(tables.to_index(target.port) == TiTables::kNoIndex,
                      "arrival ports are not TI To ports");
                if (tables.to_index(nets[wire].from) == TiTables::kNoIndex ||
                    truth == SingleSourceDijkstra::kUnreachable || truth == 0) {
                    continue;
                }
                arrival_total += row_score(
                    lookahead.estimate_delay(architecture, source, target),
                    truth);
                ++arrival_rows;
            }
        }
        check(arrival_rows > 5000 && arrival_total / arrival_rows > 97.0,
              "estimate to arrival To ports goes through their Net driver");

        const Node probe = architecture.parse_pin("SRB_20_300/A_FQ0");
        const Node crossing = architecture.parse_pin("SRB_74_522/ZDE[7]");
        GraphEdge net;
        check(architecture.resolved_net(crossing, net) &&
                  architecture.x_of(net.to.inst) > 89 &&
                  lookahead.estimate_delay(architecture, probe, net.to) <=
                      lookahead.estimate_delay(architecture, probe, crossing) +
                          net.delay,
              "Block-shifted Net driver reaches its arrival To port");
    }

    // 到达端口 I_w 借用驱动端 Z_w 的表并平移 δ_w：近场窗口内与端口图精确
    // 最短路逐点相等（T(I_w, D) = T(Z_w, D + δ_w)）。
    for (const char* pin : {"SRB_40_270/ISEA[0]", "SRB_40_270/ILW[3]"}) {
        const PortId port = architecture.parse_pin(pin).port;
        const std::uint16_t from = tables.from_index(port);
        check(from != TiTables::kNoIndex && tables.shifted(from),
              std::string("arrival port borrows its driver table: ") + pin);
        if (from == TiTables::kNoIndex) {
            continue;
        }
        const std::vector<std::uint32_t> reference =
            window_distances(architecture, port, kRadius);
        bool same = true;
        int compared = 0;
        for (std::size_t target = 0; target < architecture.port_count();
             ++target) {
            const std::uint16_t to =
                tables.to_index(static_cast<PortId>(target));
            if (to == TiTables::kNoIndex) {
                continue;
            }
            for (int dy = -kRadius; dy <= kRadius; ++dy) {
                for (int dx = -kRadius; dx <= kRadius; ++dx) {
                    const int x = dx + tables.shift_x(from);
                    const int y = dy + tables.shift_y(from);
                    if ((dx == 0 && dy == 0) || !ti_near(x, y)) {
                        continue;
                    }
                    const std::uint32_t exact =
                        reference[(static_cast<std::size_t>(kRadius + dy) *
                                       side +
                                   static_cast<std::size_t>(kRadius + dx)) *
                                      architecture.port_count() +
                                  target];
                    if (exact == 0xFFFFFFFFU) {
                        continue;
                    }
                    same = same && tables.cost(from, to, x, y) == exact;
                    ++compared;
                }
            }
        }
        check(same && compared > 10000,
              std::string("shifted driver table is exact near ") + pin);
    }

    // 两端在同一 Block 行带、分处 Block 列两侧：穿越 / 绕行候选比直接
    // 查表更接近精确值。
    const Node west = architecture.parse_pin("SRB_60_120/A_FQ0");
    search.run(west);
    const std::uint16_t from = tables.from_index(west.port);
    double detour_total = 0.0;
    double direct_total = 0.0;
    for (int x = 95; x < 120; x += 3) {
        for (int y = 100; y < 150; y += 7) {
            const Node target = architecture.parse_pin(
                "SRB_" + std::to_string(x) + '_' + std::to_string(y) + "/A_H5");
            const TotalDelay truth = search.distance(target);
            const TotalDelay direct =
                tables.cost(from, tables.to_index(target.port), x - 60,
                            y - 120) +
                architecture.line_delay(west, target);
            detour_total += row_score(
                lookahead.estimate_delay(architecture, west, target), truth);
            direct_total += row_score(direct, truth);
        }
    }
    check(detour_total > direct_total,
          "Block detour candidates improve same-band crossing estimates");

    // 批量估计：随机请求（大多不在 TI 表内）、TI 端口对、跨 Block 行带与
    // 列内、不规则第一跳的源点，都必须与逐行估计相同。
    std::vector<PortId> from_ports;
    std::vector<PortId> to_ports;
    for (std::size_t port = 0; port < architecture.port_count(); ++port) {
        if (tables.from_index(static_cast<PortId>(port)) !=
            TiTables::kNoIndex) {
            from_ports.push_back(static_cast<PortId>(port));
        }
        if (tables.to_index(static_cast<PortId>(port)) != TiTables::kNoIndex) {
            to_ports.push_back(static_cast<PortId>(port));
        }
    }
    std::vector<RequestEndpoints> requests =
        random_requests(architecture, random, 20000);
    for (RequestEndpoints& request :
         random_requests(architecture, random, 60000)) {
        request.from_port = from_ports[random() % from_ports.size()];
        request.to_port = to_ports[random() % to_ports.size()];
        requests.push_back(request);
    }
    for (const char* pin : {"SRB_74_522/ZDE[7]", "SRB_60_120/A_FQ0",
                            "SRB_80_160/ZLE[0]", "SRB_119_549/ZLE[0]"}) {
        const Node source = architecture.parse_pin(pin);
        for (int sample = 0; sample < 2000; ++sample) {
            const Instance& target = instances[random() % instances.size()];
            requests.push_back({architecture.x_of(source.inst),
                                architecture.y_of(source.inst), target.x,
                                target.y, source.port,
                                to_ports[random() % to_ports.size()]});
        }
    }
    // 所有不规则第一跳（Block 改变了落点）的 TI 源点：批处理从落点出发查
    // 平移后的表；一半目标在源点附近的行（同一 Block 行带，含绕行候选与落在
    // To 实例上的 Net）。
    std::vector<Node> irregular_sources;
    for (const PortId port : from_ports) {
        const std::optional<std::uint16_t> wire = architecture.net_index(port);
        if (!wire) {
            continue;
        }
        for (const Instance& instance : instances) {
            if (lookahead.irregular_first_hop(instance.x, instance.y, *wire)) {
                irregular_sources.push_back({instance.id, port});
            }
        }
    }
    check(!irregular_sources.empty(),
          "TI From ports have irregular first hops");
    for (int sample = 0; sample < 20000; ++sample) {
        const Node source =
            irregular_sources[random() % irregular_sources.size()];
        const std::uint16_t source_x = architecture.x_of(source.inst);
        const std::uint16_t source_y = architecture.y_of(source.inst);
        std::uint16_t target_x = 0;
        std::uint16_t target_y = 0;
        if (sample % 2 == 0) {
            const Instance& target = instances[random() % instances.size()];
            target_x = target.x;
            target_y = target.y;
        } else {
            const int y = static_cast<int>(source_y) +
                          static_cast<int>(random() % 41U) - 20;
            target_x =
                static_cast<std::uint16_t>(random() % Architecture::kGridWidth);
            target_y = static_cast<std::uint16_t>(
                std::clamp(y, 0, Architecture::kGridHeight - 1));
            if (architecture.instance_at(target_x, target_y) ==
                kInvalidInstId) {
                continue;
            }
        }
        requests.push_back({source_x, source_y, target_x, target_y, source.port,
                            to_ports[random() % to_ports.size()]});
    }
    // 借用驱动端表并平移的 From（I_w，平移桶）与 To 是到达端口的行（到达
    // 子桶）：随机目标、Block 列附近的落点（不规则到达格）、网格边上的
    // I_w 源点（平移后超出平面）。
    const RequestBucketMap map = lookahead.request_buckets();
    std::vector<PortId> shifted_ports;
    for (const PortId port : from_ports) {
        if (tables.shifted(tables.from_index(port))) {
            shifted_ports.push_back(port);
        }
    }
    std::vector<PortId> arrival_ports;
    for (std::size_t port = 0; port < architecture.port_count(); ++port) {
        if (map.to_arrival[port] != 0U) {
            arrival_ports.push_back(static_cast<PortId>(port));
        }
    }
    check(!shifted_ports.empty() && !arrival_ports.empty(),
          "TI tables have shifted From ports and arrival To ports");
    for (int sample = 0; sample < 60000; ++sample) {
        const Instance& source = instances[random() % instances.size()];
        RequestEndpoints request{source.x, source.y, 0, 0, 0, 0};
        request.from_port =
            sample % 3 == 0 ? from_ports[random() % from_ports.size()]
                            : shifted_ports[random() % shifted_ports.size()];
        request.to_port = sample % 3 == 1
                              ? to_ports[random() % to_ports.size()]
                              : arrival_ports[random() % arrival_ports.size()];
        const Instance* target = &instances[random() % instances.size()];
        if (sample % 4 == 0) {
            // 目标在 Block 列附近或源点附近（同一行带、近场）。
            const int x = sample % 8 == 0
                              ? 70 + static_cast<int>(random() % 26U)
                              : static_cast<int>(source.x) +
                                    static_cast<int>(random() % 25U) - 12;
            const int y = static_cast<int>(source.y) +
                          static_cast<int>(random() % 31U) - 15;
            const InstId inst = architecture.instance_at(
                static_cast<std::uint16_t>(
                    std::clamp(x, 0, Architecture::kGridWidth - 1)),
                static_cast<std::uint16_t>(
                    std::clamp(y, 0, Architecture::kGridHeight - 1)));
            if (inst != kInvalidInstId) {
                target = &instances[inst];
            }
        }
        request.to_x = target->x;
        request.to_y = target->y;
        requests.push_back(request);
    }
    for (const Instance& source : instances) {
        if (source.x > 1 && source.x + 2 < Architecture::kGridWidth &&
            source.y > 1 && source.y + 2 < Architecture::kGridHeight) {
            continue;
        }
        for (int sample = 0; sample < 4; ++sample) {
            const Instance& target = instances[random() % instances.size()];
            requests.push_back(
                {source.x, source.y, target.x, target.y,
                 shifted_ports[random() % shifted_ports.size()],
                 sample % 2 == 0
                     ? to_ports[random() % to_ports.size()]
                     : arrival_ports[random() % arrival_ports.size()]});
        }
    }
    check(batch_matches(architecture, lookahead, requests),
          std::string("TI batch estimate equals per-row estimate") +
              (lookahead.avx2() ? " (AVX2 kernels)" : ""));
    // 可移植（SSE2）内核的批处理也必须与逐行估计相同。
    lookahead.set_avx2(false);
    check(batch_matches(architecture, lookahead, requests),
          "TI batch estimate with SSE2 kernels equals per-row estimate");
    lookahead.set_avx2(true);
}

// v7 瘦身 lookahead（嵌入用，没有剖面模型）：挂接 TI 表后，TI 端口对与
// 到达端口的行与完整镜像逐值相同；平移后超出平面的 I_w 源点按 Arc 出边
// 展开，接近精确距离；批处理与逐行相同。
void test_slim_lookahead(const Architecture& architecture,
                         std::span<const std::uint8_t> lookahead_image,
                         std::span<const std::uint8_t> slim_image,
                         const std::filesystem::path& ti_path) {
    std::vector<std::uint8_t> ti_image = read_file(ti_path);
    const TiTables tables(ti_image, architecture);
    MapLookahead full(lookahead_image, architecture);
    MapLookahead slim(slim_image, architecture);
    check(full.has_profile() && !slim.has_profile() &&
              slim.version() == kLookaheadSlimVersion &&
              slim_image.size() + 100000000U < lookahead_image.size(),
          "slim lookahead drops the profile model");
    const Node some = architecture.parse_pin("SRB_20_300/A_H5");
    check(!error_of([&] {
               static_cast<void>(slim.estimate_base(architecture, some, some));
           }).empty(),
          "slim lookahead rejects profile estimates");
    full.attach_ti_tables(&tables);
    slim.attach_ti_tables(&tables);

    std::vector<PortId> from_ports;
    std::vector<PortId> shifted_ports;
    std::vector<PortId> to_ports;
    const RequestBucketMap map = slim.request_buckets();
    for (std::size_t index = 0; index < architecture.port_count(); ++index) {
        const auto port = static_cast<PortId>(index);
        const std::uint16_t source = tables.from_index(port);
        if (source != TiTables::kNoIndex) {
            (tables.shifted(source) ? shifted_ports : from_ports)
                .push_back(port);
        }
        if (tables.to_index(port) != TiTables::kNoIndex ||
            map.to_arrival[index] != 0U) {
            to_ports.push_back(port);
        }
    }
    // 端点在图里没有出边 / 入边的端口对不可达（Z* 的 Net 出了网格、I_w 没有
    // 起点落在它上面），精确数据里不会出现：完整镜像用剖面模型、瘦身镜像用
    // 单调 Line，两者可以不同。
    std::vector<bool> landed(architecture.instance_count() *
                             architecture.port_count());
    for (const Instance& instance : architecture.instances()) {
        for (const NetTemplate& net : architecture.nets()) {
            GraphEdge edge;
            if (architecture.resolved_net({instance.id, net.from}, edge)) {
                landed[std::size_t{edge.to.inst} * architecture.port_count() +
                       edge.to.port] = true;
            }
        }
    }
    const auto connected = [&](Node from, Node to) {
        GraphEdge edge;
        return (!architecture.outgoing_arcs(from.port).empty() ||
                architecture.resolved_net(from, edge)) &&
               (!architecture.incoming_arcs(to.port).empty() ||
                landed[std::size_t{to.inst} * architecture.port_count() +
                       to.port]);
    };
    std::mt19937 random(23);
    const auto instances = architecture.instances();
    std::vector<RequestEndpoints> requests;
    bool same = true;
    std::size_t compared = 0;
    for (int sample = 0; sample < 40000; ++sample) {
        const Instance& from = instances[random() % instances.size()];
        const Instance& to =
            sample % 40 == 0 ? from : instances[random() % instances.size()];
        const PortId from_port = from_ports[random() % from_ports.size()];
        const PortId to_port = to_ports[random() % to_ports.size()];
        requests.push_back({from.x, from.y, to.x, to.y, from_port, to_port});
        const Node from_node{from.id, from_port};
        const Node to_node{to.id, to_port};
        if (!connected(from_node, to_node)) {
            continue;
        }
        ++compared;
        same =
            same && slim.estimate_delay(architecture, from_node, to_node) ==
                        full.estimate_delay(architecture, from_node, to_node);
    }
    check(same && compared > 30000,
          "slim lookahead equals the full image on connected TI port pairs");

    // 网格边上的 I_w 源点：平移后的位移超出平面的目标改为按 Arc 出边展开。
    SingleSourceDijkstra search(architecture);
    double total = 0.0;
    std::size_t rows = 0;
    for (const Instance& source : instances) {
        if (source.x > 1 || rows >= 400U) {
            continue;
        }
        for (const PortId port : shifted_ports) {
            const std::uint16_t index = tables.from_index(port);
            if (tables.shift_x(index) <= 0) {
                continue;
            }
            const Node from{source.id, port};
            search.run(from);
            for (const Instance& target : instances) {
                if (target.x + 2 < Architecture::kGridWidth ||
                    target.id % 7U != 0U) {
                    continue;
                }
                const int dx = static_cast<int>(target.x) - source.x +
                               tables.shift_x(index);
                const int dy = static_cast<int>(target.y) - source.y +
                               tables.shift_y(index);
                if (TiProber::covers(dx, dy)) {
                    continue;
                }
                const PortId to_port = from_ports[random() % from_ports.size()];
                const Node to{target.id, to_port};
                if (tables.to_index(to_port) == TiTables::kNoIndex) {
                    continue;
                }
                const TotalDelay truth = search.distance(to);
                if (truth == 0U ||
                    truth == std::numeric_limits<TotalDelay>::max()) {
                    continue;
                }
                total += row_score(slim.estimate_delay(architecture, from, to),
                                   truth);
                ++rows;
                requests.push_back(
                    {source.x, source.y, target.x, target.y, port, to_port});
            }
            break;
        }
    }
    check(rows > 50 && total / static_cast<double>(rows) > 97.0,
          "slim lookahead expands Arcs for shifted sources beyond the plane");
    check(batch_matches(architecture, slim, requests),
          "slim lookahead batch estimate equals per-row estimate");
}

}  // namespace

int main(int argc, char* argv[]) {
    if (argc < 5 || argc > 7) {
        std::cerr << "usage: test_runtime <architecture.bin> "
                     "<router_lookahead.bin> <check.csv> <tmp-dir> "
                     "[ti_tables.bin [router_lookahead_slim.bin]]\n";
        return 2;
    }
    try {
        const std::vector<std::uint8_t> architecture_image = read_file(argv[1]);
        const Architecture architecture = Architecture::load(
            std::span<const std::uint8_t>(architecture_image));
        const std::vector<std::uint8_t> lookahead_image = read_file(argv[2]);
        const std::filesystem::path directory = argv[4];
        std::filesystem::create_directories(directory);
        test_request_reader(architecture, directory);
        test_result_writer(architecture, directory);
        test_pin_parsing(architecture);
        // 嵌入的是 v7 瘦身镜像（有 TI 表时）或完整镜像的帧。
        const std::string embedded = argc == 7 ? argv[6] : argv[2];
        test_embedded_frame(architecture, embedded + ".zst",
                            read_file(embedded));
        test_planes(architecture, lookahead_image);
        test_irregular_first_hops(architecture, lookahead_image);
        test_profile_batch(architecture, lookahead_image);
        test_exact_paths(architecture, lookahead_image, argv[3]);
        test_plane_rows_and_checksum();
        test_trusted_images(architecture, architecture_image, lookahead_image);
        if (argc >= 6) {
            test_ti_tables(architecture, lookahead_image, argv[3], argv[5]);
        }
        if (argc == 7) {
            const std::vector<std::uint8_t> slim_image = read_file(argv[6]);
            test_slim_lookahead(architecture, lookahead_image, slim_image,
                                argv[5]);
        }
    } catch (const std::exception& error) {
        std::cerr << "FAILED with exception: " << error.what() << '\n';
        return 1;
    }
    if (failures != 0) {
        std::cerr << failures << " check(s) failed\n";
        return 1;
    }
    std::cout << "runtime tests passed\n";
    return 0;
}
