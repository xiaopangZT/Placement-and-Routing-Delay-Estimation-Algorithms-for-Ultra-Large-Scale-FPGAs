// 一次性工具：从架构 JSON + 校准 CSV（公开答案及可选的离线精确标签）
// 生成 architecture.bin 与 router_lookahead.bin。
//
//   vtr_exact_build_lookahead [--ti-fallback] <arch-dir> <answer.csv>
//       <architecture.bin|-> [lookahead.bin [extra-answer.csv ...]]
//
// --ti-fallback：嵌入 TI 表时剖面模型只作回退，去掉短程表与距离校准表。

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <span>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/lookahead_builder.hpp"
#include "vtr_exact/types.hpp"

namespace {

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

}  // namespace

int main(int argc, char* argv[]) {
    try {
        bool ti_fallback = false;
        if (argc > 1 && std::string_view(argv[1]) == "--ti-fallback") {
            ti_fallback = true;
            --argc;
            ++argv;
        }
        if (argc < 4) {
            throw std::invalid_argument(
                "usage: vtr_exact_build_lookahead [--ti-fallback] <arch-dir> "
                "<answer.csv> <architecture.bin|-> [lookahead.bin "
                "[extra-answer.csv ...]]");
        }
        const vtr_exact::Architecture architecture =
            vtr_exact::Architecture::load(argv[1]);
        // "-" 表示不写 architecture.bin（只重建 lookahead）。
        if (std::string_view(argv[3]) != "-") {
            const std::vector<std::uint8_t> architecture_image =
                architecture.serialize();
            write_atomically(argv[3], architecture_image);
            std::cerr << "architecture: wrote " << architecture_image.size()
                      << " bytes fingerprint=0x" << std::hex
                      << architecture.fingerprint() << std::dec << '\n';
        }
        if (argc >= 5) {
            std::vector<std::filesystem::path> answers{argv[2]};
            for (int index = 5; index < argc; ++index) {
                answers.emplace_back(argv[index]);
            }
            const std::vector<std::uint8_t> lookahead_image =
                vtr_exact::build_lookahead_image(architecture, answers, true,
                                                 ti_fallback);
            write_atomically(argv[4], lookahead_image);
            std::cerr << "lookahead: wrote " << lookahead_image.size()
                      << " bytes\n";
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "vtr_exact_build_lookahead: " << error.what() << '\n';
        return 1;
    }
}
