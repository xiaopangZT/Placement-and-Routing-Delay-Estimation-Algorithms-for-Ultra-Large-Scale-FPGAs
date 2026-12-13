#pragma once

// 嵌入镜像的 zstd 压缩容器：构建期压缩 architecture.bin / lookahead.bin /
// ti_tables.bin 并附上帧的校验和，运行期核对后解压到 2 MiB 对齐的堆内存
// （大页提示），再交给原有加载器校验。

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>
#include <vector>

namespace vtr_exact {

// 拥有一段按 2 MiB 对齐的字节；大表随机访问时可减少 TLB 未命中。
class ImageBuffer {
public:
    ImageBuffer() = default;
    explicit ImageBuffer(std::size_t size);

    [[nodiscard]] std::span<std::uint8_t> bytes() noexcept {
        return {data_.get(), size_};
    }
    [[nodiscard]] std::span<const std::uint8_t> bytes() const noexcept {
        return {data_.get(), size_};
    }

private:
    struct Free {
        void operator()(std::uint8_t* pointer) const noexcept;
    };
    std::unique_ptr<std::uint8_t, Free> data_;
    std::size_t size_{};
};

// 嵌入的镜像：一个记录原始大小的 zstd 帧，其后紧跟一个 zstd 可跳过帧
// （魔数 kImageChecksumMagic、内容 8 字节），内容是前一帧字节的
// lookahead_checksum（小端）。解压前核对它：TI 表的帧约 68 MB，求和约
// 0.02 s，解压出的约 1 GB 载荷就不必再求校验和（TiTables 的
// verify_checksum）。zstd 解码器本身跳过可跳过帧，.zst 文件仍可用 zstd
// 命令解压。
inline constexpr std::uint32_t kImageChecksumMagic = 0x184D2A5EU;
inline constexpr std::size_t kImageChecksumBytes = 16;

// 核对帧之后的校验和，再解压其中的 zstd 帧；帧必须记录原始大小。失败抛
// DataError。
[[nodiscard]] ImageBuffer decompress_image(
    std::span<const std::uint8_t> embedded, std::string_view what);

// compress_image 的匹配器参数，0 为压缩级别的默认值：哈希链、哈希表与
// 搜索深度，长距离匹配的桶与哈希表大小。TI 帧用 28 / 26 / 10 与 6 / 27
// （比默认小约 2 MB，压缩约需 8 GB 内存、8 分钟）。
struct CompressionTuning {
    int chain_log{};
    int hash_log{};
    int search_log{};
    int ldm_bucket_log{};
    int ldm_hash_log{};
};

// 仅离线工具链接：level 1..22，threads=0 表示单线程；window_log 不为 0
// 时用 2^window_log 字节的窗口（至多 2^30）并开启长距离匹配。返回单个
// zstd 帧（不带校验和）。
[[nodiscard]] std::vector<std::uint8_t> compress_image(
    std::span<const std::uint8_t> raw, int level, unsigned threads,
    int window_log = 0, const CompressionTuning& tuning = {});

// 仅离线工具链接：在 compress_image 的帧之后追加校验和可跳过帧，得到
// decompress_image 接受的嵌入镜像。
void append_image_checksum(std::vector<std::uint8_t>& frame);

}  // namespace vtr_exact
