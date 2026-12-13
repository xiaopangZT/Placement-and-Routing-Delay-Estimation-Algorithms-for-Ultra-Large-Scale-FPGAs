// 构建期工具：把 architecture.bin / router_lookahead.bin / ti_tables.bin
// 压成 zstd 帧并附上帧的校验和（compressed_image.hpp），供
// embedded_architecture.S 嵌入，使 estimate 保持在 100 MB 以内。最高级别
// + 128 MB 窗口与长距离匹配：TI 表里相距数十 MB 的相似表（A/B 双胞胎、
// 同类端口的平面与偏移）也能互相引用，比 19 级默认窗口小约 6 MB；解码端
// 一次解压到完整缓冲，速度与内存不变。

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "vtr_exact/compressed_image.hpp"
#include "vtr_exact/types.hpp"

namespace {

constexpr int kCompressionLevel = 22;
// 默认窗口 2^27；TI 表用 window=30 与更深的匹配器（CMake 传入，见
// CompressionTuning；构建期约 8 GB 内存，帧比窗口 2^27 小约 5.5 MB）。
constexpr int kWindowLog = 27;

[[nodiscard]] std::vector<std::uint8_t> read_file(
    const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input || input.tellg() < 0) {
        throw vtr_exact::DataError(path.string() + ": cannot read image");
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(input.tellg()));
    input.seekg(0);
    if (!input.read(reinterpret_cast<char*>(bytes.data()),
                    static_cast<std::streamsize>(bytes.size()))) {
        throw vtr_exact::DataError(path.string() + ": cannot read image");
    }
    return bytes;
}

void write_atomically(const std::filesystem::path& destination,
                      const std::vector<std::uint8_t>& bytes) {
    const std::filesystem::path temporary = destination.string() + ".tmp";
    {
        std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
        output.write(reinterpret_cast<const char*>(bytes.data()),
                     static_cast<std::streamsize>(bytes.size()));
        output.close();
        if (!output) {
            throw vtr_exact::DataError(temporary.string() +
                                       ": failed while writing image");
        }
    }
    std::filesystem::rename(temporary, destination);
}

}  // namespace

int main(int argc, char* argv[]) {
    try {
        if (argc < 3) {
            throw std::invalid_argument(
                "usage: vtr_exact_compress_image <image.bin> <image.bin.zst> "
                "[window=<log>] [chain=<log>] [hash=<log>] [search=<log>] "
                "[ldmbucket=<log>] [ldmhash=<log>]");
        }
        int window_log = kWindowLog;
        vtr_exact::CompressionTuning tuning;
        for (int index = 3; index < argc; ++index) {
            const std::string_view option = argv[index];
            const std::size_t equal = option.find('=');
            const std::string_view name = option.substr(0, equal);
            const int value =
                equal == std::string_view::npos
                    ? 0
                    : std::stoi(std::string(option.substr(equal + 1U)));
            if (name == "window") {
                window_log = value;
            } else if (name == "chain") {
                tuning.chain_log = value;
            } else if (name == "hash") {
                tuning.hash_log = value;
            } else if (name == "search") {
                tuning.search_log = value;
            } else if (name == "ldmbucket") {
                tuning.ldm_bucket_log = value;
            } else if (name == "ldmhash") {
                tuning.ldm_hash_log = value;
            } else {
                throw std::invalid_argument("unknown option '" +
                                            std::string(option) + "'");
            }
        }
        const std::vector<std::uint8_t> raw = read_file(argv[1]);
        const unsigned threads =
            std::max(1U, std::thread::hardware_concurrency());
        std::vector<std::uint8_t> frame = vtr_exact::compress_image(
            raw, kCompressionLevel, threads, window_log, tuning);
        vtr_exact::append_image_checksum(frame);
        // 立即回读校验，避免把损坏的帧嵌入可执行文件。
        const vtr_exact::ImageBuffer check =
            vtr_exact::decompress_image(frame, argv[2]);
        if (check.bytes().size() != raw.size() ||
            !std::equal(raw.begin(), raw.end(), check.bytes().begin())) {
            throw vtr_exact::DataError("compressed image does not round-trip");
        }
        write_atomically(argv[2], frame);
        std::cerr << "compressed " << argv[1] << ": " << raw.size() << " -> "
                  << frame.size() << " bytes\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "vtr_exact_compress_image: " << error.what() << '\n';
        return 1;
    }
}
