#include "vtr_exact/compressed_image.hpp"

// 构建期压缩：只链接进离线工具，不进入 estimate。

#include <algorithm>
#include <limits>
#include <memory>
#include <string>

#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/types.hpp"
#include "zstd.h"

namespace vtr_exact {
namespace {

struct ContextFree {
    void operator()(ZSTD_CCtx* context) const noexcept {
        ZSTD_freeCCtx(context);
    }
};

void check(std::size_t result, std::string_view what) {
    if (ZSTD_isError(result) != 0U) {
        throw DataError(std::string(what) + ": " + ZSTD_getErrorName(result));
    }
}

}  // namespace

std::vector<std::uint8_t> compress_image(std::span<const std::uint8_t> raw,
                                         int level, unsigned threads,
                                         int window_log,
                                         const CompressionTuning& tuning) {
    if (level < 1 || level > ZSTD_maxCLevel()) {
        throw DataError("invalid zstd compression level");
    }
    const std::unique_ptr<ZSTD_CCtx, ContextFree> context(ZSTD_createCCtx());
    if (!context) {
        throw DataError("cannot create zstd compression context");
    }
    check(ZSTD_CCtx_setParameter(context.get(), ZSTD_c_compressionLevel, level),
          "zstd level");
    // 不写帧内容校验（XXH64，解压时要对约 1 GB 的 TI 载荷求和）：嵌入
    // 镜像由 append_image_checksum 记下压缩帧本身的校验和。
    check(ZSTD_CCtx_setParameter(context.get(), ZSTD_c_checksumFlag, 0),
          "zstd checksum");
    check(ZSTD_CCtx_setParameter(context.get(), ZSTD_c_contentSizeFlag, 1),
          "zstd content size");
    if (window_log != 0) {
        // 长窗口 + 长距离匹配：相距数十 MB 的相似表（例如 A/B 双胞胎、
        // 同类端口的平面）也能互相引用。解码端一次解压到完整缓冲
        // （decompress_image 用一次性的 ZSTD_decompress，只有流式解码才检查
        // 窗口上限），不需要额外的窗口内存；窗口 2^30 时压缩约需 6 GB。
        if (window_log < 10 || window_log > 30) {
            throw DataError("zstd window log must be 10..30");
        }
        check(
            ZSTD_CCtx_setParameter(context.get(), ZSTD_c_windowLog, window_log),
            "zstd window log");
        check(ZSTD_CCtx_setParameter(context.get(),
                                     ZSTD_c_enableLongDistanceMatching, 1),
              "zstd long distance matching");
    }
    const auto tune = [&context](ZSTD_cParameter parameter, int value,
                                 std::string_view what) {
        if (value != 0) {
            check(ZSTD_CCtx_setParameter(context.get(), parameter, value),
                  what);
        }
    };
    tune(ZSTD_c_chainLog, tuning.chain_log, "zstd chain log");
    tune(ZSTD_c_hashLog, tuning.hash_log, "zstd hash log");
    tune(ZSTD_c_searchLog, tuning.search_log, "zstd search log");
    tune(ZSTD_c_ldmBucketSizeLog, tuning.ldm_bucket_log,
         "zstd long-distance bucket size log");
    tune(ZSTD_c_ldmHashLog, tuning.ldm_hash_log, "zstd long-distance hash log");
    if (threads >= 1U) {
        // nbWorkers>=1 时输出与线程数无关；0 为另一种（单线程）帧切分。
        check(ZSTD_CCtx_setParameter(
                  context.get(), ZSTD_c_nbWorkers,
                  static_cast<int>(std::min<unsigned>(
                      threads,
                      static_cast<unsigned>(std::numeric_limits<int>::max())))),
              "zstd workers");
    }
    std::vector<std::uint8_t> frame(ZSTD_compressBound(raw.size()));
    const std::size_t written = ZSTD_compress2(
        context.get(), frame.data(), frame.size(), raw.data(), raw.size());
    check(written, "zstd compression");
    frame.resize(written);
    return frame;
}

void append_image_checksum(std::vector<std::uint8_t>& frame) {
    const std::uint64_t checksum = lookahead_checksum(frame);
    const auto append = [&frame](std::uint64_t value, unsigned bytes) {
        for (unsigned byte = 0; byte < bytes; ++byte) {
            frame.push_back(static_cast<std::uint8_t>(value >> (8U * byte)));
        }
    };
    append(kImageChecksumMagic, 4);
    append(8U, 4);
    append(checksum, 8);
}

}  // namespace vtr_exact
