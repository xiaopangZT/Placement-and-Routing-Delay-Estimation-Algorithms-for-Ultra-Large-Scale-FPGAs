#include "vtr_exact/compressed_image.hpp"

// 运行期解压：estimate 只链接 zstd 解码器。

#include <sys/mman.h>

#include <cstdlib>
#include <string>

#include "vtr_exact/lookahead_format.hpp"
#include "vtr_exact/types.hpp"
#include "zstd.h"

namespace vtr_exact {
namespace {

constexpr std::size_t kImageAlignment = std::size_t{1} << 21U;

[[nodiscard]] std::uint64_t load_le(const std::uint8_t* bytes,
                                    unsigned count) noexcept {
    std::uint64_t value = 0;
    for (unsigned byte = 0; byte < count; ++byte) {
        value |= static_cast<std::uint64_t>(bytes[byte]) << (8U * byte);
    }
    return value;
}

}  // namespace

void ImageBuffer::Free::operator()(std::uint8_t* pointer) const noexcept {
    std::free(pointer);
}

ImageBuffer::ImageBuffer(std::size_t size) : size_(size) {
    if (size == 0) {
        return;
    }
    const std::size_t rounded =
        (size + kImageAlignment - 1U) / kImageAlignment * kImageAlignment;
    void* memory = std::aligned_alloc(kImageAlignment, rounded);
    if (memory == nullptr) {
        throw DataError("cannot allocate " + std::to_string(size) +
                        " bytes for an embedded image");
    }
    // 只是提示；内核未开启透明大页时忽略返回值。
    (void)madvise(memory, rounded, MADV_HUGEPAGE);
    data_.reset(static_cast<std::uint8_t*>(memory));
}

ImageBuffer decompress_image(std::span<const std::uint8_t> embedded,
                             std::string_view what) {
    if (embedded.size() <= kImageChecksumBytes) {
        throw DataError(std::string(what) + ": embedded image is truncated");
    }
    const std::span<const std::uint8_t> frame =
        embedded.first(embedded.size() - kImageChecksumBytes);
    const std::uint8_t* const trailer = embedded.data() + frame.size();
    if (load_le(trailer, 4) != kImageChecksumMagic ||
        load_le(trailer + 4, 4) != 8U ||
        ZSTD_findFrameCompressedSize(frame.data(), frame.size()) !=
            frame.size()) {
        throw DataError(std::string(what) +
                        ": embedded image has no frame checksum");
    }
    if (lookahead_checksum(frame) != load_le(trailer + 8, 8)) {
        throw DataError(std::string(what) + ": embedded image checksum failed");
    }
    const unsigned long long size =
        ZSTD_getFrameContentSize(frame.data(), frame.size());
    if (size == ZSTD_CONTENTSIZE_ERROR || size == ZSTD_CONTENTSIZE_UNKNOWN ||
        size == 0) {
        throw DataError(std::string(what) +
                        ": embedded image is not a sized zstd frame");
    }
    if (size > (std::size_t{1} << 31U)) {
        throw DataError(std::string(what) + ": embedded image is too large");
    }
    ImageBuffer image(static_cast<std::size_t>(size));
    const std::span<std::uint8_t> output = image.bytes();
    const std::size_t written = ZSTD_decompress(output.data(), output.size(),
                                                frame.data(), frame.size());
    if (ZSTD_isError(written) != 0U) {
        throw DataError(std::string(what) + ": zstd decompression failed: " +
                        ZSTD_getErrorName(written));
    }
    if (written != output.size()) {
        throw DataError(std::string(what) +
                        ": decompressed size differs from the frame header");
    }
    return image;
}

}  // namespace vtr_exact
