#pragma once

// CSV 请求/答案/校验文件的流式读取，以及带引号字段的写出。
// 文件构造按行读取，不把整文件装入内存。QueryRecord 里的
// from_text / to_text 只在下一次 next() 之前有效。

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/compressed_image.hpp"

namespace vtr_exact {

// 由表头推断：From,To | From,To,delay/Delay | From,To,Min Delay,Path
enum class CsvKind : std::uint8_t { kRequest, kAnswer, kCheck };

struct QueryRecord {
    std::string_view from_text;
    std::string_view to_text;
    Node from;
    Node to;
    std::optional<TotalDelay> expected_delay;  // answer / check
    std::vector<Node> expected_path;  // check：'|'-分隔的 pin 序列
};

class QueryCsvReader {
public:
    QueryCsvReader(const std::filesystem::path& path,
                   const Architecture& architecture);
    // text 必须在 reader 生存期内保持有效；不复制缓冲区。
    QueryCsvReader(std::string_view text, const Architecture& architecture,
                   std::string_view origin = "<memory>");

    QueryCsvReader(const QueryCsvReader&) = delete;
    QueryCsvReader(QueryCsvReader&&) = delete;
    QueryCsvReader& operator=(const QueryCsvReader&) = delete;
    QueryCsvReader& operator=(QueryCsvReader&&) = delete;

    [[nodiscard]] CsvKind kind() const noexcept { return kind_; }
    [[nodiscard]] std::string_view origin() const noexcept { return origin_; }
    [[nodiscard]] std::size_t line_number() const noexcept {
        return record_line_;
    }
    // 读下一条有效记录；文件结束返回 false。
    bool next(QueryRecord& record);

private:
    void parse_header();
    bool next_line(std::string_view& line);
    bool parse_fields(std::string_view line,
                      std::vector<std::string_view>& fields);
    [[noreturn]] void fail(std::string_view message) const;

    std::string origin_;
    const Architecture& architecture_;
    std::vector<char> file_buffer_;
    std::ifstream input_;
    std::string line_storage_;
    std::string_view buffer_;
    std::size_t cursor_{};
    CsvKind kind_{CsvKind::kRequest};
    std::size_t physical_line_{1};
    std::size_t record_line_{1};
    std::vector<std::string_view> fields_;
    std::vector<std::string> owned_fields_;  // 含引号转义时的自有存储
};

// 一块官方请求：每行两端的坐标与端口，以及写出时要用的文本。
//   - 原文行（text_length[i] > 0）：写出时整段复制原始 "From,To"，它位于
//     text + text_offset[i]，其后至少 kRequestTextPadding 字节可读；
//   - 解码行（text_length[i] == 0，例如含引号字段）：解码后的 From / To
//     按出现顺序放在 generic 中。
// 两端坐标与端口：不分桶时按输入顺序放在 endpoints；分桶时
// （RequestChunkReader::set_buckets）endpoints 不填，buckets[b].rows() 按
// 输入顺序存放桶 b 的行，keys[i] 为第 i 行的桶
// （MapLookahead::estimate_buckets）。
// 视图只在下一次 RequestChunkReader::next_chunk 之前有效。
inline constexpr std::size_t kRequestTextPadding = 64;

struct RequestChunk {
    std::size_t rows{};
    bool bucketed{};
    std::vector<RequestEndpoints> endpoints;  // 不分桶：至少 rows 项
    std::vector<RequestBucket> buckets;       // 分桶
    std::vector<std::uint16_t> keys;          // 分桶：至少 rows 项
    std::vector<std::uint32_t> text_offset;
    std::vector<std::uint8_t> text_length;
    std::vector<std::pair<std::string, std::string>> generic;
    const char* text{};

    [[nodiscard]] std::span<const RequestEndpoints> requests() const noexcept {
        return {endpoints.data(), bucketed ? 0U : rows};
    }
    [[nodiscard]] std::span<const std::uint16_t> bucket_keys() const noexcept {
        return {keys.data(), bucketed ? rows : 0U};
    }
};

// 官方请求文件的分块读取：每次读入约 chunk_bytes 字节、解析其中全部完整
// 行，只接受 From,To 表头。行语义与 QueryCsvReader 文件模式一致（按 '\n'
// 分行、去掉一个行尾 '\r'、跳过空行、支持带引号字段），报错带物理行号。
// 规范行 SRB_<x>_<y>/<端口>,SRB_<x>_<y>/<端口>（坐标 1～3 位、端口名不超过
// 8 字节）走 SWAR 快路径；其余行逐行交给原有解析逻辑，结果与报错不变。
// chunk_bytes 是 4 KiB 的整数倍时先尝试 O_DIRECT 读取（绕过页缓存，内存
// 受限时省掉页回收），文件系统不支持时自动退回普通读取。
class RequestChunkReader {
public:
    static constexpr std::size_t kDefaultChunkBytes = std::size_t{64} << 20U;

    RequestChunkReader(const std::filesystem::path& path,
                       const Architecture& architecture,
                       std::size_t chunk_bytes = kDefaultChunkBytes);
    ~RequestChunkReader();

    RequestChunkReader(const RequestChunkReader&) = delete;
    RequestChunkReader(RequestChunkReader&&) = delete;
    RequestChunkReader& operator=(const RequestChunkReader&) = delete;
    RequestChunkReader& operator=(RequestChunkReader&&) = delete;

    // 读入并解析下一块；得到至少一行时返回 true，文件结束返回 false。
    [[nodiscard]] bool next_chunk(RequestChunk& chunk);
    [[nodiscard]] bool direct_io() const noexcept { return direct_; }
    // 之后的块在解析时按 map 分桶（见 RequestChunk）；map 的端口数必须与
    // 架构相同，桶号不超过 fallback。
    void set_buckets(RequestBucketMap map);
    // 快路径是否用按 CPU 选用的 AVX2 / BMI2 版本（默认按 CPU 检测；两种
    // 实现接受的行与结果相同）。测试用 set_simd(false) 比较两种实现。
    void set_simd(bool enabled) noexcept;
    [[nodiscard]] bool simd() const noexcept { return bmi2_; }

private:
    [[nodiscard]] char* data() noexcept {
        return reinterpret_cast<char*>(storage_.bytes().data());
    }
    void allocate(std::size_t slack);
    // 未消费数据 [begin_, end_) 移到读取区之前（必要时扩大缓冲），再把读取区
    // 读满或读到文件尾。
    void relocate();
    void fill();
    [[nodiscard]] std::size_t read_some(char* destination, std::size_t bytes);
    void parse_header();
    void parse_lines(std::size_t begin, std::size_t end, RequestChunk& chunk);
    // 规范行快路径：可移植的 SWAR 版本，以及 target("avx2,bmi,bmi2") 区段内
    // 的 AVX2 版本（64 字节位图找行尾与逗号、两端坐标一次 SIMD 换算；只在
    // 支持的 CPU 上调用）。两者接受的行与结果相同。
    void parse_rows(std::size_t begin, std::size_t end, RequestChunk& chunk);
    void parse_rows_avx2(std::size_t begin, std::size_t end,
                         RequestChunk& chunk);
    void parse_generic(std::string_view line, RequestChunk& chunk);
    // 第 row 行的两端：不分桶时写 endpoints[row]，分桶时追加到所在的桶。
    template <bool kBucketed>
    void store_request(RequestChunk& chunk, std::size_t row,
                       const RequestEndpoints& request) const;
    void reserve_rows(RequestChunk& chunk, std::size_t rows) const;
    [[noreturn]] void fail(std::string_view message) const;

    std::string origin_;
    const Architecture& architecture_;
    int fd_{-1};
    bool direct_{};
    bool eof_{};
    bool pending_{};  // [begin_, end_) 含尚未解析的新数据
    std::size_t chunk_bytes_{};
    // 缓冲布局（相对 data()，2 MiB 对齐）：[slack_ | 读取区 chunk_bytes_ |
    // 余量]；读取区起点 4 KiB 对齐，未读完的行搬到它前面。
    ImageBuffer storage_;
    std::size_t slack_{};
    std::size_t begin_{};
    std::size_t end_{};
    std::size_t physical_line_{1};
    std::size_t min_line_bytes_{1};
    // 端口名按小端打包成 64 位键的开放寻址表，以及有实例的坐标位图。
    std::vector<std::uint64_t> port_words_;
    std::vector<PortId> port_ids_;
    unsigned port_shift_{};
    std::vector<std::uint64_t> valid_cells_;
    // AVX2 快路径的端口表：键的乘法哈希直接定位，每个键只看一格（见
    // csv.cpp 的 kPortEntryMultiplier）；与家位置冲突的端口不放进来，走通用
    // 路径。格里只存表项下标（port_slots_，16 KB），表项紧凑存放
    // （port_entries_，前两项是空格用的哑项），整张表约 24 KB（6～8 个
    // 4 KB 页，T20 的整格表项是 128 KB）。
    // 表项同时带分桶用的字段（set_buckets 填写）：行的桶为
    // (From 项.bucket & To 项.to_mask) + To 项.to_offset，与
    // RequestBucketMap::bucket 相同。
    struct PortEntry {
        std::uint64_t key{};
        PortId port{kInvalidPortId};
        std::uint16_t bucket{};  // 作为 From 端口的桶
        // 作为 To 端口：TI To 端口与到达端口为 0xFFFF，其余为 0
        std::uint16_t to_mask{};
        // 作为 To 端口：TI To 端口为 0，到达端口为到达子桶偏移，其余为
        // 回退桶
        std::uint16_t to_offset{};
    };
    std::vector<std::uint16_t> port_slots_;
    std::vector<PortEntry> port_entries_;
    std::vector<std::string_view> fields_;
    std::vector<std::string> decoded_;
    bool bucketed_{};
    bool bmi2_{};  // parse_rows_avx2 可用（构造时按 CPU 检测）
    RequestBucketMap buckets_;
};

void write_csv_field(std::ostream& output, std::string_view value);

// 固定缓冲区批量写出官方结果：From,To,Delay。生命周期覆盖 close。direct
// 时先尝试 O_DIRECT（绕过页缓存），不支持时自动退回普通写出。缓冲
// buffer_bytes 为 4 KiB 的整数倍、至少 64 KiB。write_chunk 的行先写进
// L1 大小的暂存区，再按整 64 字节用非临时存储搬进写出缓冲：MB 级的写出
// 缓冲不挤占末级缓存（估计阶段的 TI 表），也省掉目标行的读入。
class ResultCsvWriter {
public:
    static constexpr std::size_t kDefaultBufferBytes = std::size_t{8} << 20U;
    static constexpr std::size_t kStagingBytes = std::size_t{16} << 10U;

    explicit ResultCsvWriter(const std::filesystem::path& path,
                             bool direct = true,
                             std::size_t buffer_bytes = kDefaultBufferBytes);
    ResultCsvWriter(const ResultCsvWriter&) = delete;
    ResultCsvWriter(ResultCsvWriter&&) = delete;
    ResultCsvWriter& operator=(const ResultCsvWriter&) = delete;
    ResultCsvWriter& operator=(ResultCsvWriter&&) = delete;
    ~ResultCsvWriter();

    void write_header();
    void write_row(std::string_view from, std::string_view to,
                   TotalDelay delay);
    // chunk 的第 i 行加 delays[i]（delays 至少 chunk.rows 项）；与逐行
    // write_row(from, to, delay) 的输出相同。
    void write_chunk(const RequestChunk& chunk,
                     std::span<const TotalDelay> delays);
    void close();
    [[nodiscard]] bool direct_io() const noexcept { return direct_; }

private:
    [[nodiscard]] char* data() noexcept {
        return reinterpret_cast<char*>(storage_.bytes().data());
    }
    void append(std::string_view text);
    // 暂存区搬进写出缓冲（必要时先 flush）；all 为假时不足 64 字节的尾部
    // 留在暂存区，下次接着搬（写出缓冲的写入点保持 64 字节对齐）。
    void drain(bool all);
    void flush(bool final);
    void write_out(const char* bytes, std::size_t size);
    void disable_direct();
    [[noreturn]] void fail() const;

    std::filesystem::path path_;
    std::size_t buffer_bytes_{};
    int fd_{-1};
    bool direct_{};
    ImageBuffer storage_;  // 2 MiB 对齐（同读取缓冲）
    std::size_t used_{};
    bool closed_{};
    std::size_t staged_{};
    // 暂存区之后留一整行（原文行最长 255 字节 + 后缀）的余量。
    alignas(64) char staging_[kStagingBytes + 320]{};
};

}  // namespace vtr_exact
