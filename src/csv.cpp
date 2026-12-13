#include "vtr_exact/csv.hpp"

// 请求/答案/校验 CSV 的流式解析（支持 RFC4180 风格引号字段）。
// 文件路径按行读取；内存构造仍以调用方提供的缓冲为视图。官方请求按块
// 读取（规范行走 SWAR 快路径），结果经固定缓冲写出；两者都优先 O_DIRECT。

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#if defined(__SSE2__)
#include <emmintrin.h>
#endif
#if defined(__x86_64__) && defined(__GNUC__)
#include <immintrin.h>
#endif

#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstring>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <string>

namespace vtr_exact {
namespace {

constexpr std::size_t kCsvFileBufferBytes = 1U << 20U;
// 一行结果的最大附加字节：',' + 10 位十进制 + '\n'。
constexpr std::size_t kRowSuffixBytes = 12;
// O_DIRECT 要求的缓冲地址、文件偏移与长度对齐（覆盖常见的 512 B / 4 KiB
// 逻辑块）。
constexpr std::size_t kIoAlignment = 4096;
// 读取区之后的余量：快路径的 8 字节读取越过行尾、文件尾补的 '\n'，以及
// 写出时固定 48 字节的原文复制。
constexpr std::size_t kReadPadding = 2 * kRequestTextPadding;
constexpr std::size_t kInitialSlack = std::size_t{64} << 10U;
// 缓冲内偏移按 uint32 存放。
constexpr std::size_t kMaximumReadBuffer = std::size_t{1} << 31U;
// 原文行写出时一次复制的固定字节数，不超过它的行不必按长度调用 memcpy。
constexpr std::size_t kFixedCopyBytes = 48;
static_assert(kFixedCopyBytes <= kRequestTextPadding);
// 原文流的软件预取：读入区与原文都是顺序访问，但与其他进程争用内存带宽时
// 硬件预取跟不上。解析预取 2 KB 之后的输入，写出预取 64 行之后的原文（本机
// 3 个带宽陪跑下解析 −9、写出 −15 ns/行，单独运行合计 −1.4 ns/行；距离取在
// 实测平坦区中间：解析 0.5～2 KB、写出 32～128 行）。
constexpr std::size_t kInputPrefetchBytes = 2048;
constexpr std::size_t kTextPrefetchRows = 64;

// 预取 base + offset。按整数相加：越过缓冲末尾时不构成越界指针，预取本身
// 也不会出错。
inline void prefetch_at(const char* base, std::size_t offset) noexcept {
    __builtin_prefetch(reinterpret_cast<const void*>(
        reinterpret_cast<std::uintptr_t>(base) + offset));
}

#if defined(O_DIRECT)
constexpr int kDirectFlag = O_DIRECT;
#else
constexpr int kDirectFlag = 0;
#endif

// SWAR 快路径按小端字节序解释 8 字节读取。
constexpr bool kSwarPins = std::endian::native == std::endian::little;

#if defined(__x86_64__) && defined(__GNUC__)
// 快路径另编译一份 BMI2 版本，按运行期 CPU 检测选用。
#define VTR_EXACT_PARSE_BMI2 1
#endif

// 只对普通文件开 O_DIRECT（管道上 O_DIRECT 表示分包模式）。文件系统不支持
// 时 fcntl 返回 EINVAL，保持普通 I/O。
[[nodiscard]] bool enable_direct(int descriptor) noexcept {
    if constexpr (kDirectFlag == 0) {
        return false;
    }
    struct stat info {};
    if (::fstat(descriptor, &info) != 0 || !S_ISREG(info.st_mode)) {
        return false;
    }
    const int flags = ::fcntl(descriptor, F_GETFL);
    return flags >= 0 && ::fcntl(descriptor, F_SETFL, flags | kDirectFlag) == 0;
}

[[nodiscard]] std::size_t round_up(std::size_t value, std::size_t step) {
    return (value + step - 1U) / step * step;
}

[[nodiscard]] std::uint64_t load_word(const char* text) noexcept {
    std::uint64_t word;
    std::memcpy(&word, text, sizeof(word));
    return word;
}

// word 中第一个等于 value 的字节下标，没有时为 8。haszero 技巧只在第一个
// 命中字节之上可能误报，取最低位（第一个命中）是精确的。
[[nodiscard]] std::uint64_t byte_hits(std::uint64_t word,
                                      std::uint8_t value) noexcept {
    const std::uint64_t x = word ^ (0x0101010101010101ULL * value);
    return (x - 0x0101010101010101ULL) & ~x & 0x8080808080808080ULL;
}

[[nodiscard]] unsigned first_hit(std::uint64_t hits) noexcept {
    return hits == 0U ? 8U
                      : static_cast<unsigned>(std::countr_zero(hits)) >> 3U;
}

// word 中不是 '0'..'9' 的字节置最高位：异或 '0' 后数字变成 0..9，再看
// 是否 >= 10（低 7 位加 0x76 不会向相邻字节进位，原值 >= 0x80 的字节由
// 或运算补上）。
[[nodiscard]] std::uint64_t non_digits(std::uint64_t word) noexcept {
    const std::uint64_t value = word ^ 0x3030303030303030ULL;
    return (((value & 0x7F7F7F7F7F7F7F7FULL) + 0x7676767676767676ULL) | value) &
           0x8080808080808080ULL;
}

// word 中第一个小于 14 的字节（'\n'、'\r' 等控制字符）置最高位；与
// byte_hits 一样只在第一个命中之上可能误报。
[[nodiscard]] std::uint64_t control_hits(std::uint64_t word) noexcept {
    return (word - 0x0E0E0E0E0E0E0E0EULL) & ~word & 0x8080808080808080ULL;
}

[[nodiscard]] std::uint64_t low_bytes(unsigned count) noexcept {
    return (std::uint64_t{1} << (8U * count)) - 1U;
}

// values 的低 count（1..3）个字节（已减去 '0' 的数字）的十进制值。
[[nodiscard]] unsigned leading_value(std::uint64_t values,
                                     unsigned count) noexcept {
    const std::uint64_t digits = (values << (8U * (3U - count))) & 0xFFFFFFU;
    return static_cast<unsigned>((digits & 0xFFU) * 100U +
                                 ((digits >> 8U) & 0xFFU) * 10U +
                                 (digits >> 16U));
}

[[nodiscard]] std::uint64_t pack_port_name(std::string_view name) noexcept {
    std::uint64_t word = 0;
    std::memcpy(&word, name.data(), name.size());
    return word;
}

// 规范 pin 快路径用到的只读表（局部副本，循环里不必经 this 重新加载）。
struct PinTables {
    const std::uint64_t* port_words{};  // 端口名打包键，开放寻址
    const PortId* port_ids{};
    std::size_t port_mask{};
    unsigned port_shift{};
    const std::uint64_t* valid_cells{};  // 有实例的坐标位图
};

[[nodiscard]] inline PortId find_port(const PinTables& tables,
                                      std::uint64_t key) noexcept {
    for (std::size_t slot = static_cast<std::size_t>(
             (key * 0x9E3779B97F4A7C15ULL) >> tables.port_shift);
         ; slot = (slot + 1U) & tables.port_mask) {
        const PortId id = tables.port_ids[slot];
        if (id == kInvalidPortId || tables.port_words[slot] == key) {
            return id;
        }
    }
}

// AVX2 快路径的端口表（RequestChunkReader::PortEntry）：8192 格，键乘以
// kPortEntryMultiplier 取高 13 位为格号。乘数是离线对比赛架构的 496 个
// 端口名搜索出来的，使它们各占一格（查表只比一次键，没有探测循环）；对
// 其他架构结果仍然正确，只是与家位置冲突的端口走通用路径。格里存 uint16
// 表项下标：128 KB 的整格表项让解析阶段的读 dTLB 缺失从 0.11 涨到 0.87
// 次/行，下标表 16 KB、表项约 8 KB。
constexpr unsigned kPortEntryBits = 13;
constexpr std::size_t kPortEntries = std::size_t{1} << kPortEntryBits;
constexpr std::uint64_t kPortEntryMultiplier = 0x145103C7FF5E1D1FULL;

[[nodiscard]] constexpr std::size_t port_entry_slot(
    std::uint64_t key) noexcept {
    return static_cast<std::size_t>((key * kPortEntryMultiplier) >>
                                    (64U - kPortEntryBits));
}

// 空格指向两个哑项之一，其键取一个家位置不在该格的值（0 号格指向键为 1
// 的第 1 项，其余指向键为 0 的第 0 项），输入的键不会在空格上比较相等。
constexpr std::uint16_t kPortEntryDummies = 2;
static_assert(port_entry_slot(0) == 0U && port_entry_slot(1) != 0U);

// 快路径把四个坐标作一次 8 字节存储、两个端口作一次 4 字节存储。
static_assert(sizeof(RequestEndpoints) == 12U &&
              offsetof(RequestEndpoints, from_port) == 8U &&
              offsetof(RequestEndpoints, to_port) == 10U);

// 坐标段 "xxx_yyy/" 的两段数字（values 已减去 '0'）的十进制值：标量版。
[[gnu::always_inline]] inline void coordinates_swar(std::uint64_t values,
                                                    unsigned x_digits,
                                                    unsigned y_digits,
                                                    unsigned& x,
                                                    unsigned& y) noexcept {
    x = leading_value(values, x_digits);
    y = leading_value(values >> (8U * (x_digits + 1U)), y_digits);
}

// 解析 text 开头的规范 pin SRB_<x>_<y>/<端口>（坐标 1～3 位，端口名不超过
// 8 字节），端口名在 ','（From）或第一个控制字符（To，必须是 '\n' 或
// '\r'）处结束；返回结束位置，不是规范形式时返回 nullptr。
template <bool kTo>
[[gnu::always_inline]] inline const char* parse_pin(const PinTables& tables,
                                                    const char* text,
                                                    std::uint16_t& x,
                                                    std::uint16_t& y,
                                                    PortId& port) noexcept {
    constexpr std::uint32_t kPrefix = 0x5F425253U;  // "SRB_"
    std::uint32_t prefix;
    std::memcpy(&prefix, text, sizeof(prefix));
    if (prefix != kPrefix) {
        return nullptr;
    }
    // "xxx_yyy/" 最长正好 8 字节：前两个非数字字节必须依次是 '_' 与 '/'，
    // 两段数字的长度与合法性一次得出。
    const char* const field = text + 4;
    const std::uint64_t word = load_word(field);
    const std::uint64_t separators = non_digits(word);
    const unsigned x_digits = first_hit(separators);
    const unsigned slash = first_hit(separators & (separators - 1U));
    const unsigned y_digits = slash - x_digits - 1U;
    if (x_digits - 1U > 2U || y_digits - 1U > 2U || field[x_digits] != '_' ||
        field[slash] != '/') {
        return nullptr;
    }
    unsigned x_value;
    unsigned y_value;
    coordinates_swar(word ^ 0x3030303030303030ULL, x_digits, y_digits, x_value,
                     y_value);
    if (x_value >= Architecture::kGridWidth ||
        y_value >= Architecture::kGridHeight) {
        return nullptr;
    }
    const std::size_t cell =
        std::size_t{y_value} * Architecture::kGridWidth + x_value;
    if (((tables.valid_cells[cell >> 6U] >> (cell & 63U)) & 1U) == 0U) {
        return nullptr;  // Gap Block：交给通用路径报错
    }
    const char* const cursor = field + slash + 1U;
    const std::uint64_t name = load_word(cursor);
    unsigned length = 0;
    if constexpr (kTo) {
        length = first_hit(control_hits(name));
        if (cursor[length] != '\n' && cursor[length] != '\r') {
            return nullptr;
        }
    } else {
        length = first_hit(byte_hits(name, ','));
        if (cursor[length] != ',') {
            return nullptr;
        }
    }
    if (length == 0U) {
        return nullptr;
    }
    const std::uint64_t key = length == 8U ? name : name & low_bytes(length);
    const PortId id = find_port(tables, key);
    if (id == kInvalidPortId) {
        return nullptr;
    }
    x = static_cast<std::uint16_t>(x_value);
    y = static_cast<std::uint16_t>(y_value);
    port = id;
    return cursor + length;
}

constexpr char kDigitPairs[] =
    "00010203040506070809101112131415161718192021222324252627282930313233343536"
    "37383940414243444546474849505152535455565758596061626364656667686970717273"
    "7475767778798081828384858687888990919293949596979899";

// 与 std::to_chars 结果相同；五位以内（常见延时）查两位数字表。
[[nodiscard]] char* append_delay(char* output, TotalDelay value) noexcept {
    if (value >= 100000U) {
        return std::to_chars(output, output + 10, value).ptr;
    }
    const std::size_t digits = value < 10U      ? 1U
                               : value < 100U   ? 2U
                               : value < 1000U  ? 3U
                               : value < 10000U ? 4U
                                                : 5U;
    char* const end = output + digits;
    char* cursor = end;
    while (value >= 100U) {
        const TotalDelay next = value / 100U;
        cursor -= 2;
        std::memcpy(cursor, kDigitPairs + 2U * (value - next * 100U), 2);
        value = next;
    }
    if (value >= 10U) {
        std::memcpy(cursor - 2, kDigitPairs + 2U * value, 2);
    } else {
        cursor[-1] = static_cast<char>('0' + value);
    }
    return end;
}

// 同 append_delay；四位以内（实测 99.99% 的行）不用分支：两段两位数字拼成
// 带前导零的 4 字节，按位数右移去掉前导零后整 4 字节写出（output 之后至少
// 可写 4 字节）。
[[gnu::always_inline]] inline char* append_delay_fast(
    char* output, TotalDelay value) noexcept {
    if (value >= 10000U) [[unlikely]] {
        return append_delay(output, value);
    }
    // value < 43699 时 value * 5243 >> 19 等于 value / 100。
    const std::uint32_t high = (value * 5243U) >> 19U;
    const std::uint32_t low = value - high * 100U;
    std::uint16_t high_pair;
    std::uint16_t low_pair;
    std::memcpy(&high_pair, kDigitPairs + 2U * high, 2);
    std::memcpy(&low_pair, kDigitPairs + 2U * low, 2);
    const std::uint32_t digits = 1U + static_cast<std::uint32_t>(value > 9U) +
                                 static_cast<std::uint32_t>(value > 99U) +
                                 static_cast<std::uint32_t>(value > 999U);
    const std::uint32_t word =
        (std::uint32_t{high_pair} | (std::uint32_t{low_pair} << 16U)) >>
        (8U * (4U - digits));
    std::memcpy(output, &word, 4);
    return output + digits;
}

[[nodiscard]] std::string_view trim(std::string_view text) {
    while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) {
        text.remove_prefix(1);
    }
    while (!text.empty() && (text.back() == ' ' || text.back() == '\t')) {
        text.remove_suffix(1);
    }
    return text;
}

[[nodiscard]] TotalDelay parse_delay(std::string_view text) {
    TotalDelay result{};
    const auto [end, error] =
        std::from_chars(text.data(), text.data() + text.size(), result);
    if (text.empty() || error != std::errc{} ||
        end != text.data() + text.size()) {
        throw DataError("delay must be an unsigned 32-bit integer");
    }
    return result;
}

[[nodiscard]] bool contains_quote(std::string_view text) noexcept {
    return text.find('"') != std::string_view::npos;
}

// 切分一行 CSV；含引号转义时把解码文本放进 owned，fields 指向它。
// 引号未闭合或引号字段后紧跟非逗号字符时返回 false。
bool split_csv_fields(std::string_view line,
                      std::vector<std::string_view>& fields,
                      std::vector<std::string>& owned) {
    fields.clear();
    // 快路径：无引号时直接切分，字段指向原缓冲内视图。
    if (!contains_quote(line)) {
        std::size_t begin = 0;
        while (true) {
            const std::size_t comma = line.find(',', begin);
            if (comma == std::string_view::npos) {
                fields.push_back(line.substr(begin));
                return true;
            }
            fields.push_back(line.substr(begin, comma - begin));
            begin = comma + 1U;
        }
    }

    owned.clear();
    std::size_t index = 0;
    while (index <= line.size()) {
        if (index == line.size()) {
            owned.emplace_back();
            break;
        }
        if (line[index] == '"') {
            std::string decoded;
            ++index;
            bool closed = false;
            while (index < line.size()) {
                if (line[index] == '"') {
                    if (index + 1U < line.size() && line[index + 1U] == '"') {
                        decoded.push_back('"');
                        index += 2U;
                        continue;
                    }
                    closed = true;
                    ++index;
                    break;
                }
                decoded.push_back(line[index]);
                ++index;
            }
            if (!closed) {
                return false;
            }
            owned.push_back(std::move(decoded));
            if (index == line.size()) {
                break;
            }
            if (line[index] != ',') {
                return false;
            }
            ++index;
            continue;
        }
        const std::size_t comma = line.find(',', index);
        if (comma == std::string_view::npos) {
            owned.emplace_back(line.substr(index));
            break;
        }
        owned.emplace_back(line.substr(index, comma - index));
        index = comma + 1U;
    }
    fields.reserve(owned.size());
    for (const std::string& field : owned) {
        fields.emplace_back(field);
    }
    return true;
}

}  // namespace

QueryCsvReader::QueryCsvReader(const std::filesystem::path& path,
                               const Architecture& architecture)
    : origin_(path.string()),
      architecture_(architecture),
      file_buffer_(kCsvFileBufferBytes) {
    if (auto* buf = input_.rdbuf(); buf != nullptr) {
        buf->pubsetbuf(file_buffer_.data(),
                       static_cast<std::streamsize>(file_buffer_.size()));
    }
    input_.open(path, std::ios::binary);
    if (!input_) {
        throw DataError(origin_ + ": cannot open CSV file");
    }
    line_storage_.reserve(128U);
    parse_header();
}

QueryCsvReader::QueryCsvReader(std::string_view text,
                               const Architecture& architecture,
                               std::string_view origin)
    : origin_(origin), architecture_(architecture), buffer_(text) {
    parse_header();
}

void QueryCsvReader::parse_header() {
    std::string_view header_line;
    if (!next_line(header_line)) {
        fail("CSV file is empty");
    }
    if (header_line.starts_with("\xEF\xBB\xBF")) {
        header_line.remove_prefix(3);
    }
    if (!parse_fields(header_line, fields_)) {
        fail("unterminated quoted field");
    }
    if (fields_ == std::vector<std::string_view>{"From", "To"}) {
        kind_ = CsvKind::kRequest;
    } else if (fields_ ==
                   std::vector<std::string_view>{"From", "To", "delay"} ||
               fields_ ==
                   std::vector<std::string_view>{"From", "To", "Delay"}) {
        kind_ = CsvKind::kAnswer;
    } else if (fields_ == std::vector<std::string_view>{"From", "To",
                                                        "Min Delay", "Path"}) {
        kind_ = CsvKind::kCheck;
    } else {
        fail("unsupported CSV header");
    }
}

// 按物理行推进；兼容 \n / \r\n。
bool QueryCsvReader::next_line(std::string_view& line) {
    if (input_.is_open()) {
        record_line_ = physical_line_;
        if (!std::getline(input_, line_storage_)) {
            if (input_.eof()) {
                return false;
            }
            fail("failed while reading CSV file");
        }
        if (!line_storage_.empty() && line_storage_.back() == '\r') {
            line_storage_.pop_back();
        }
        line = line_storage_;
        ++physical_line_;
        return true;
    }
    if (cursor_ >= buffer_.size()) {
        return false;
    }
    record_line_ = physical_line_;
    const char* const data = buffer_.data();
    const std::size_t size = buffer_.size();
    std::size_t begin = cursor_;
    std::size_t end = begin;
    while (end < size && data[end] != '\n' && data[end] != '\r') {
        ++end;
    }
    line = std::string_view(data + begin, end - begin);
    if (end < size && data[end] == '\r') {
        ++end;
    }
    if (end < size && data[end] == '\n') {
        ++end;
    }
    cursor_ = end;
    ++physical_line_;
    return true;
}

bool QueryCsvReader::parse_fields(std::string_view line,
                                  std::vector<std::string_view>& fields) {
    return split_csv_fields(line, fields, owned_fields_);
}

bool QueryCsvReader::next(QueryRecord& record) {
    std::string_view line;
    do {
        if (!next_line(line)) {
            return false;
        }
    } while (line.empty());

    if (kind_ == CsvKind::kRequest && !contains_quote(line)) {
        const std::size_t comma = line.find(',');
        if (comma != std::string_view::npos &&
            line.find(',', comma + 1U) == std::string_view::npos) {
            try {
                record.expected_path.clear();
                record.expected_delay.reset();
                record.from_text = line.substr(0, comma);
                record.to_text = line.substr(comma + 1U);
                record.from = architecture_.parse_pin(record.from_text);
                record.to = architecture_.parse_pin(record.to_text);
                return true;
            } catch (const DataError& error) {
                fail(error.what());
            }
        }
    }

    if (!parse_fields(line, fields_)) {
        fail("unterminated quoted field");
    }
    const std::size_t expected_fields =
        kind_ == CsvKind::kRequest ? 2U : (kind_ == CsvKind::kAnswer ? 3U : 4U);
    if (fields_.size() != expected_fields) {
        fail("expected " + std::to_string(expected_fields) + " fields, found " +
             std::to_string(fields_.size()));
    }
    try {
        record.expected_path.clear();
        record.expected_delay.reset();
        record.from_text = fields_[0];
        record.to_text = fields_[1];
        record.from = architecture_.parse_pin(record.from_text);
        record.to = architecture_.parse_pin(record.to_text);
        if (kind_ == CsvKind::kAnswer || kind_ == CsvKind::kCheck) {
            record.expected_delay = parse_delay(fields_[2]);
        }
        if (kind_ == CsvKind::kCheck) {
            std::string_view remaining = fields_[3];
            while (true) {
                const std::size_t separator = remaining.find('|');
                const std::string_view pin =
                    trim(remaining.substr(0, separator));
                if (pin.empty()) {
                    throw DataError("Path contains an empty pin");
                }
                record.expected_path.push_back(architecture_.parse_pin(pin));
                if (separator == std::string_view::npos) {
                    break;
                }
                remaining.remove_prefix(separator + 1U);
            }
        }
        return true;
    } catch (const DataError& error) {
        fail(error.what());
    }
}

void QueryCsvReader::fail(std::string_view message) const {
    throw DataError(origin_ + ':' + std::to_string(record_line_) + ": " +
                    std::string(message));
}

RequestChunkReader::RequestChunkReader(const std::filesystem::path& path,
                                       const Architecture& architecture,
                                       std::size_t chunk_bytes)
    : origin_(path.string()),
      architecture_(architecture),
      chunk_bytes_(std::max<std::size_t>(chunk_bytes, 1U)) {
    if (chunk_bytes_ > kMaximumReadBuffer / 2U) {
        throw DataError(origin_ + ": request chunk size is too large");
    }
    // 端口名打包表：容量至少为端口数的 8 倍，探测几乎总是一次命中。
    std::size_t capacity = 16;
    unsigned bits = 4;
    while (capacity < architecture.port_count() * 8U) {
        capacity *= 2U;
        ++bits;
    }
    port_words_.assign(capacity, 0);
    port_ids_.assign(capacity, kInvalidPortId);
    port_shift_ = 64U - bits;
    port_slots_.assign(kPortEntries, 0);
    port_slots_[0] = 1;
    port_entries_.assign(kPortEntryDummies, PortEntry{});
    port_entries_[1].key = 1;
    port_entries_.reserve(kPortEntryDummies + architecture.port_count());
    std::size_t shortest = std::numeric_limits<std::size_t>::max();
    for (std::size_t id = 0; id < architecture.port_count(); ++id) {
        const std::string& name =
            architecture.port(static_cast<PortId>(id)).name;
        shortest = std::min(shortest, std::max<std::size_t>(name.size(), 1U));
        // 名字按 0 补齐成 64 位键：不含 NUL 的不同名字（含不同长度）键也
        // 不同，查表只需比较键。
        if (name.empty() || name.size() > sizeof(std::uint64_t) ||
            name.find('\0') != std::string::npos) {
            continue;  // 只能走通用路径
        }
        const std::uint64_t word = pack_port_name(name);
        std::size_t slot = static_cast<std::size_t>(
            (word * 0x9E3779B97F4A7C15ULL) >> port_shift_);
        while (port_ids_[slot] != kInvalidPortId) {
            slot = (slot + 1U) & (capacity - 1U);
        }
        port_words_[slot] = word;
        port_ids_[slot] = static_cast<PortId>(id);
        std::uint16_t& entry = port_slots_[port_entry_slot(word)];
        if (entry < kPortEntryDummies &&
            port_entries_.size() <= std::numeric_limits<std::uint16_t>::max()) {
            entry = static_cast<std::uint16_t>(port_entries_.size());
            port_entries_.push_back(
                PortEntry{.key = word, .port = static_cast<PortId>(id)});
        }
    }
    // 最短合法行："SRB_x_y/" + 最短端口名，两端加 ',' 与换行。
    if (shortest == std::numeric_limits<std::size_t>::max()) {
        shortest = 1;
    }
    min_line_bytes_ = 2U * (8U + shortest) + 2U;
    valid_cells_.assign(
        (std::size_t{Architecture::kGridWidth} * Architecture::kGridHeight +
         63U) /
            64U,
        0U);
    for (const Instance& instance : architecture.instances()) {
        const std::size_t cell =
            std::size_t{instance.y} * Architecture::kGridWidth + instance.x;
        valid_cells_[cell >> 6U] |= std::uint64_t{1} << (cell & 63U);
    }

    set_simd(true);
    allocate(kInitialSlack);
    fd_ = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd_ < 0) {
        throw DataError(origin_ + ": cannot open CSV file");
    }
    direct_ = chunk_bytes_ % kIoAlignment == 0U && enable_direct(fd_);
    try {
        parse_header();
    } catch (...) {
        ::close(fd_);
        throw;
    }
}

RequestChunkReader::~RequestChunkReader() {
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

void RequestChunkReader::allocate(std::size_t slack) {
    const std::size_t bytes = slack + chunk_bytes_ + kReadPadding;
    if (bytes > kMaximumReadBuffer) {
        fail("request line is too long");
    }
    // 2 MiB 对齐并在触页前请求透明大页：O_DIRECT 读取逐页钉住用户页，
    // 大页时每 2 MiB 只钉一次（内核不支持大页时照常工作）。
    ImageBuffer storage(bytes);
    const std::size_t size = end_ - begin_;
    if (size != 0U) {
        std::memcpy(storage.bytes().data() + slack - size, data() + begin_,
                    size);
    }
    storage_ = std::move(storage);
    slack_ = slack;
    begin_ = slack_ - size;
    end_ = slack_;
}

void RequestChunkReader::relocate() {
    const std::size_t size = end_ - begin_;
    if (size > slack_) {
        allocate(round_up(size * 2U, kIoAlignment));
        return;
    }
    if (begin_ != slack_ - size) {
        std::memmove(data() + slack_ - size, data() + begin_, size);
    }
    begin_ = slack_ - size;
    end_ = slack_;
}

std::size_t RequestChunkReader::read_some(char* destination,
                                          std::size_t bytes) {
    while (true) {
        const ssize_t got = ::read(fd_, destination, bytes);
        if (got >= 0) {
            return static_cast<std::size_t>(got);
        }
        if (errno == EINTR) {
            continue;
        }
        // 文件系统接受了 O_DIRECT 打开但拒绝这次读取（对齐要求不同或
        // 中途出现短读）：退回普通读取后重试。
        if (errno == EINVAL && direct_) {
            const int flags = ::fcntl(fd_, F_GETFL);
            if (flags >= 0 &&
                ::fcntl(fd_, F_SETFL, flags & ~kDirectFlag) == 0) {
                direct_ = false;
                continue;
            }
        }
        fail("failed while reading CSV file");
    }
}

void RequestChunkReader::fill() {
    std::size_t got = 0;
    while (got < chunk_bytes_) {
        const std::size_t read =
            read_some(data() + slack_ + got, chunk_bytes_ - got);
        if (read == 0) {
            eof_ = true;
            break;
        }
        got += read;
    }
    end_ = slack_ + got;
    // 快路径会越过行尾读几个字节：余量清零，结果不依赖未初始化内存。
    std::memset(data() + end_, 0, kReadPadding);
}

void RequestChunkReader::parse_header() {
    relocate();
    fill();
    std::string_view header;
    while (true) {
        const char* const begin = data() + begin_;
        const auto* newline =
            static_cast<const char*>(std::memchr(begin, '\n', end_ - begin_));
        if (newline != nullptr) {
            header = std::string_view(
                begin, static_cast<std::size_t>(newline - begin));
            begin_ = static_cast<std::size_t>(newline - data()) + 1U;
            break;
        }
        if (eof_) {
            if (begin_ == end_) {
                fail("CSV file is empty");
            }
            header = std::string_view(begin, end_ - begin_);
            begin_ = end_;
            break;
        }
        relocate();
        fill();
    }
    if (!header.empty() && header.back() == '\r') {
        header.remove_suffix(1);
    }
    if (header.starts_with("\xEF\xBB\xBF")) {
        header.remove_prefix(3);
    }
    if (!split_csv_fields(header, fields_, decoded_)) {
        fail("unterminated quoted field");
    }
    if (fields_ != std::vector<std::string_view>{"From", "To"}) {
        throw DataError(origin_ + ": expected CSV header From,To");
    }
    physical_line_ = 2;
    pending_ = true;
}

void RequestChunkReader::set_simd(bool enabled) noexcept {
#if defined(VTR_EXACT_PARSE_BMI2)
    bmi2_ = enabled && __builtin_cpu_supports("avx2") != 0 &&
            __builtin_cpu_supports("bmi") != 0 &&
            __builtin_cpu_supports("bmi2") != 0;
#else
    static_cast<void>(enabled);
    bmi2_ = false;
#endif
}

void RequestChunkReader::set_buckets(RequestBucketMap map) {
    const std::size_t ports = architecture_.port_count();
    if (map.from_bucket.size() != ports || map.to_covered.size() != ports ||
        (map.arrival_offset != 0U &&
         (map.to_arrival.size() != ports ||
          map.arrival_offset != std::size_t{map.fallback} + 1U)) ||
        std::any_of(
            map.from_bucket.begin(), map.from_bucket.end(),
            [&map](std::uint16_t bucket) { return bucket > map.fallback; })) {
        throw std::invalid_argument("request bucket map does not match");
    }
    for (PortEntry& entry : port_entries_) {
        if (entry.port != kInvalidPortId) {
            const bool covered = map.to_covered[entry.port] != 0U;
            const bool arrival = !covered && map.arrival_offset != 0U &&
                                 map.to_arrival[entry.port] != 0U;
            entry.bucket = map.from_bucket[entry.port];
            entry.to_mask = covered || arrival ? 0xFFFFU : 0U;
            entry.to_offset = covered   ? std::uint16_t{0}
                              : arrival ? map.arrival_offset
                                        : map.fallback;
        }
    }
    buckets_ = std::move(map);
    bucketed_ = true;
}

void RequestChunkReader::reserve_rows(RequestChunk& chunk,
                                      std::size_t rows) const {
    if (chunk.text_offset.size() < rows) {
        chunk.text_offset.resize(rows);
        chunk.text_length.resize(rows);
    }
    std::vector<RequestEndpoints>& endpoints = chunk.endpoints;
    if (!bucketed_ && endpoints.size() < rows) {
        endpoints.resize(rows);
    }
    if (bucketed_ && chunk.keys.size() < rows) {
        chunk.keys.resize(rows);
    }
}

template <bool kBucketed>
inline void RequestChunkReader::store_request(
    RequestChunk& chunk, std::size_t row,
    const RequestEndpoints& request) const {
    if constexpr (kBucketed) {
        const std::uint16_t key =
            buckets_.bucket(request.from_port, request.to_port);
        chunk.keys[row] = key;
        chunk.buckets[key].push_back(request);
    } else {
        chunk.endpoints[row] = request;
    }
}

void RequestChunkReader::parse_lines(std::size_t begin, std::size_t end,
                                     RequestChunk& chunk) {
#if defined(VTR_EXACT_PARSE_BMI2)
    if (bmi2_) {
        parse_rows_avx2(begin, end, chunk);
        return;
    }
#endif
    parse_rows(begin, end, chunk);
}

// 可移植快路径：逐个 pin 用 SWAR 找分隔符并换算坐标，To 端口名在第一个
// 控制字符处结束。
void RequestChunkReader::parse_rows(std::size_t begin, std::size_t end,
                                    RequestChunk& chunk) {
    // 分桶与否在整段内不变：两份循环。
    const auto rows_of = [&]<bool kBucketed>() {
        reserve_rows(chunk, (end - begin) / min_line_bytes_ + 1U);
        char* const base = data();
        const char* cursor = base + begin;
        const char* const stop = base + end;
        std::size_t rows = chunk.rows;
        const PinTables tables{.port_words = port_words_.data(),
                               .port_ids = port_ids_.data(),
                               .port_mask = port_ids_.size() - 1U,
                               .port_shift = port_shift_,
                               .valid_cells = valid_cells_.data()};
        while (cursor < stop) {
            if (*cursor == '\n') {
                ++cursor;
                ++physical_line_;
                continue;
            }
            if (rows == chunk.text_offset.size()) {
                reserve_rows(chunk, rows * 2U);
            }
            prefetch_at(cursor, kInputPrefetchBytes);
            if constexpr (kSwarPins) {
                RequestEndpoints request;
                const char* const from_end =
                    parse_pin<false>(tables, cursor, request.from_x,
                                     request.from_y, request.from_port);
                const char* const to_end =
                    from_end == nullptr
                        ? nullptr
                        : parse_pin<true>(tables, from_end + 1, request.to_x,
                                          request.to_y, request.to_port);
                if (to_end != nullptr &&
                    (*to_end == '\n' || to_end[1] == '\n')) {
                    store_request<kBucketed>(chunk, rows, request);
                    chunk.text_offset[rows] =
                        static_cast<std::uint32_t>(cursor - base);
                    chunk.text_length[rows] =
                        static_cast<std::uint8_t>(to_end - cursor);
                    ++rows;
                    cursor = to_end + (*to_end == '\n' ? 1 : 2);
                    ++physical_line_;
                    continue;
                }
            }
            // 区间以 '\n' 结尾，一定能找到。
            const auto* newline = static_cast<const char*>(std::memchr(
                cursor, '\n', static_cast<std::size_t>(stop - cursor)));
            std::string_view line(cursor,
                                  static_cast<std::size_t>(newline - cursor));
            if (!line.empty() && line.back() == '\r') {
                line.remove_suffix(1);
            }
            if (!line.empty()) {
                chunk.rows = rows;
                parse_generic(line, chunk);
                rows = chunk.rows;
            }
            cursor = newline + 1;
            ++physical_line_;
        }
        chunk.rows = rows;
    };
    if (bucketed_) {
        rows_of.template operator()<true>();
    } else {
        rows_of.template operator()<false>();
    }
}

#if defined(VTR_EXACT_PARSE_BMI2)
#pragma GCC push_options
#pragma GCC target("avx2,bmi,bmi2")
namespace {

// 字节重排表，下标为四段数字的位数（各 1..3）：
// [From x - 1][From y - 1][To x - 1][To y - 1]。输入的低 8 字节是 From 的
// 坐标段 "x_y/..."，高 8 字节是 To 的；四段数字各自右对齐到 4 字节组
// 0..3 的字节 0..2（百位、十位、个位，缺位为 0）。
struct alignas(16) QuadShuffle {
    std::int8_t bytes[16];
};

[[nodiscard]] constexpr QuadShuffle quad_shuffle(unsigned index) {
    const unsigned digits[4] = {index / 27U + 1U, index / 9U % 3U + 1U,
                                index / 3U % 3U + 1U, index % 3U + 1U};
    const unsigned start[4] = {0U, digits[0] + 1U, 8U, 8U + digits[2] + 1U};
    QuadShuffle result{};
    for (std::int8_t& value : result.bytes) {
        value = -128;  // pshufb：最高位置 1 的位置填 0
    }
    for (unsigned group = 0; group < 4U; ++group) {
        for (unsigned digit = 0; digit < digits[group]; ++digit) {
            result.bytes[4U * group + 3U - digits[group] + digit] =
                static_cast<std::int8_t>(start[group] + digit);
        }
    }
    return result;
}

[[nodiscard]] constexpr std::array<QuadShuffle, 81> make_quad_shuffles() {
    std::array<QuadShuffle, 81> table{};
    for (unsigned index = 0; index < table.size(); ++index) {
        table[index] = quad_shuffle(index);
    }
    return table;
}

constexpr std::array<QuadShuffle, 81> kQuadShuffles = make_quad_shuffles();

// 64 字节（low、high 两半）中等于 target 的字节位图。
[[gnu::always_inline]] inline std::uint64_t byte_mask64(
    __m256i low, __m256i high, __m256i target) noexcept {
    return static_cast<std::uint32_t>(
               _mm256_movemask_epi8(_mm256_cmpeq_epi8(low, target))) |
           (static_cast<std::uint64_t>(static_cast<std::uint32_t>(
                _mm256_movemask_epi8(_mm256_cmpeq_epi8(high, target))))
            << 32U);
}

}  // namespace

// AVX2 快路径：每行从行首装载 64 字节，一次得到 '\n' 与 ',' 的位图（行长
// 不到 64 字节时，下一行的起点不必等本行解析完）；两端的坐标段拼进一个
// xmm，一次比较得到非数字 / '_' / '/' 的位图，一次 pshufb + pmaddubsw +
// pmaddwd 换算四个坐标，一次比较做范围检查；端口名长度由逗号与行尾直接
// 得出。端口在 port_slots_ 里只看一格（键相等即命中，表项同时给出桶），
// 记录从寄存器直接写进桶。接受的行与 parse_rows 完全相同（To 端口名到行尾
// 为止：行尾之前若有控制字符或 ','，查不到端口，同样交给通用路径；不在家
// 位置的端口也交给通用路径），其余行交给 parse_generic，结果、报错与行号
// 不变。表指针与常量都放在局部变量里（uint8 的
// text_length 存储会让编译器以为成员可能被改）。热循环里不数行号：每个
// 非空行都写一行（或报错），行号 = 起始行号 + 新增行数 + 空行数，只在交给
// 通用路径与返回时算出。合法行（规范行与通用路径接受的行）都不短于
// min_line_bytes_，所以预留的行数一定够；容量检查只放在通用路径里。
void RequestChunkReader::parse_rows_avx2(std::size_t begin, std::size_t end,
                                         RequestChunk& chunk) {
    const auto rows_of = [&]<bool kBucketed>() {
        reserve_rows(chunk, chunk.rows + (end - begin) / min_line_bytes_ + 1U);
        char* const base = data();
        const char* cursor = base + begin;
        const char* const stop = base + end;
        std::size_t rows = chunk.rows;
        const std::size_t first_row = rows;
        const std::size_t first_line = physical_line_;
        std::size_t blank = 0;  // 空行（含只有 '\r' 的行）
        std::size_t capacity = chunk.text_offset.size();
        std::uint32_t* text_offset = chunk.text_offset.data();
        std::uint8_t* text_length = chunk.text_length.data();
        std::uint16_t* keys = chunk.keys.data();
        RequestEndpoints* endpoints = chunk.endpoints.data();
        RequestBucket* const buckets = chunk.buckets.data();
        const std::uint16_t* const port_slots = port_slots_.data();
        const PortEntry* const ports = port_entries_.data();
        const std::uint64_t* const valid_cells = valid_cells_.data();
        const __m256i newline_v = _mm256_set1_epi8('\n');
        const __m256i comma_v = _mm256_set1_epi8(',');
        const __m128i zero_v = _mm_set1_epi8('0');
        const __m128i nine_v = _mm_set1_epi8(9);
        const __m128i under_v = _mm_set1_epi8('_');
        const __m128i slash_v = _mm_set1_epi8('/');
        const __m128i weights = _mm_setr_epi8(100, 10, 1, 0, 100, 10, 1, 0, 100,
                                              10, 1, 0, 100, 10, 1, 0);
        const __m128i ones = _mm_set1_epi16(1);
        const __m128i limits =
            _mm_setr_epi32(Architecture::kGridWidth, Architecture::kGridHeight,
                           Architecture::kGridWidth, Architecture::kGridHeight);
        const __m128i cell_weights = _mm_setr_epi16(
            1, Architecture::kGridWidth, 1, Architecture::kGridWidth, 1,
            Architecture::kGridWidth, 1, Architecture::kGridWidth);
        constexpr std::uint32_t kPrefix = 0x5F425253U;  // "SRB_"
        while (cursor < stop) {
            if (*cursor == '\n') {
                ++cursor;
                ++blank;
                continue;
            }
            prefetch_at(cursor, kInputPrefetchBytes);
            // 读取区之后有余量，从任何行首读 64 字节都不越界。
            const __m256i low =
                _mm256_loadu_si256(reinterpret_cast<const __m256i*>(cursor));
            const __m256i high = _mm256_loadu_si256(
                reinterpret_cast<const __m256i*>(cursor + 32));
            const std::uint64_t newlines = byte_mask64(low, high, newline_v);
            const char* newline;
            if (newlines != 0U) [[likely]] {
                const auto length =
                    static_cast<unsigned>(std::countr_zero(newlines));
                newline = cursor + length;
                // 没有逗号时 comma 取行尾（之后的读取都在本行与余量之内）。
                const std::uint64_t commas =
                    (byte_mask64(low, high, comma_v) &
                     ((std::uint64_t{1} << length) - 1U)) |
                    (std::uint64_t{1} << length);
                const auto comma =
                    static_cast<unsigned>(std::countr_zero(commas));
                const unsigned line_end =
                    length - static_cast<unsigned>(newline[-1] == '\r');
                std::uint32_t from_prefix;
                std::uint32_t to_prefix;
                std::memcpy(&from_prefix, cursor, 4);
                std::memcpy(&to_prefix, cursor + comma + 1U, 4);
                if (comma < length && from_prefix == kPrefix &&
                    to_prefix == kPrefix) {
                    const __m128i fields = _mm_unpacklo_epi64(
                        _mm_loadl_epi64(
                            reinterpret_cast<const __m128i*>(cursor + 4)),
                        _mm_loadl_epi64(reinterpret_cast<const __m128i*>(
                            cursor + comma + 5U)));
                    const __m128i shifted = _mm_sub_epi8(fields, zero_v);
                    const auto digits = static_cast<std::uint32_t>(
                        _mm_movemask_epi8(_mm_cmpeq_epi8(
                            _mm_min_epu8(shifted, nine_v), shifted)));
                    const std::uint32_t others = ~digits & 0xFFFFU;
                    const auto unders = static_cast<std::uint32_t>(
                        _mm_movemask_epi8(_mm_cmpeq_epi8(fields, under_v)));
                    const auto slashes = static_cast<std::uint32_t>(
                        _mm_movemask_epi8(_mm_cmpeq_epi8(fields, slash_v)));
                    // 每端：第一个非数字在 1..3 且是 '_'，第二个在其后
                    // 2..4 位且是 '/'。
                    const std::uint32_t others0 = others & 0xFFU;
                    const std::uint32_t others1 = others >> 8U;
                    const std::uint32_t first0 = others0 & (0U - others0);
                    const std::uint32_t rest0 = others0 & (others0 - 1U);
                    const std::uint32_t second0 = rest0 & (0U - rest0);
                    const std::uint32_t first1 = others1 & (0U - others1);
                    const std::uint32_t rest1 = others1 & (others1 - 1U);
                    const std::uint32_t second1 = rest1 & (0U - rest1);
                    const bool shape =
                        ((first0 & unders & 0x0EU) != 0U) &
                        ((second0 & slashes & (first0 * 0x1CU)) != 0U) &
                        ((first1 & (unders >> 8U) & 0x0EU) != 0U) &
                        ((second1 & (slashes >> 8U) & (first1 * 0x1CU)) != 0U);
                    if (shape) {
                        const auto x0 = static_cast<unsigned>(
                            std::countr_zero(first0 | 0x100U));
                        const auto s0 = static_cast<unsigned>(
                            std::countr_zero(second0 | 0x100U));
                        const auto x1 = static_cast<unsigned>(
                            std::countr_zero(first1 | 0x100U));
                        const auto s1 = static_cast<unsigned>(
                            std::countr_zero(second1 | 0x100U));
                        const unsigned shuffle =
                            (x0 - 1U) * 27U + (s0 - x0 - 2U) * 9U +
                            (x1 - 1U) * 3U + (s1 - x1 - 2U);
                        // 四个坐标（int32）；压成 int16 后低 8 字节正好是
                        // RequestEndpoints 的四个坐标。
                        const __m128i values = _mm_madd_epi16(
                            _mm_maddubs_epi16(
                                _mm_shuffle_epi8(
                                    shifted,
                                    _mm_load_si128(
                                        reinterpret_cast<const __m128i*>(
                                            kQuadShuffles[shuffle].bytes))),
                                weights),
                            ones);
                        const __m128i packed = _mm_packs_epi32(values, values);
                        const __m128i cells =
                            _mm_madd_epi16(packed, cell_weights);
                        const auto cell0 = static_cast<std::uint32_t>(
                            _mm_cvtsi128_si32(cells));
                        const auto cell1 = static_cast<std::uint32_t>(
                            _mm_extract_epi32(cells, 1));
                        const unsigned from_name = 5U + s0;
                        const unsigned from_length = comma - from_name;
                        const unsigned to_name = comma + 6U + s1;
                        const unsigned to_length = line_end - to_name;
                        if (_mm_movemask_ps(_mm_castsi128_ps(
                                _mm_cmplt_epi32(values, limits))) == 0xF &&
                            ((valid_cells[cell0 >> 6U] >> (cell0 & 63U)) &
                             (valid_cells[cell1 >> 6U] >> (cell1 & 63U)) &
                             1U) != 0U &&
                            from_length - 1U < 8U && to_length - 1U < 8U) {
                            const std::uint64_t from_key =
                                _bzhi_u64(load_word(cursor + from_name),
                                          from_length * 8U);
                            const std::uint64_t to_key = _bzhi_u64(
                                load_word(cursor + to_name), to_length * 8U);
                            const PortEntry& from =
                                ports[port_slots[port_entry_slot(from_key)]];
                            const PortEntry& to =
                                ports[port_slots[port_entry_slot(to_key)]];
                            if (from.key == from_key && to.key == to_key) {
                                // 记录直接写进桶（或 endpoints）：坐标的
                                // 8 字节从 xmm 存，两个端口拼成一次 4 字节
                                // 存储。
                                RequestEndpoints* record;
                                if constexpr (kBucketed) {
                                    const auto key = static_cast<std::uint16_t>(
                                        (from.bucket & to.to_mask) +
                                        to.to_offset);
                                    keys[rows] = key;
                                    RequestBucket& bucket = buckets[key];
                                    const std::uint32_t size = bucket.size;
                                    if (size == bucket.capacity) [[unlikely]] {
                                        bucket.grow();
                                    }
                                    record = bucket.data.get() + size;
                                    bucket.size = size + 1U;
                                } else {
                                    record = endpoints + rows;
                                }
                                const std::uint32_t pair =
                                    std::uint32_t{from.port} |
                                    (std::uint32_t{to.port} << 16U);
                                _mm_storel_epi64(
                                    reinterpret_cast<__m128i*>(record), packed);
                                std::memcpy(
                                    reinterpret_cast<char*>(record) +
                                        offsetof(RequestEndpoints, from_port),
                                    &pair, sizeof(pair));
                                text_offset[rows] =
                                    static_cast<std::uint32_t>(cursor - base);
                                text_length[rows] =
                                    static_cast<std::uint8_t>(line_end);
                                ++rows;
                                cursor = newline + 1;
                                continue;
                            }
                        }
                    }
                }
            } else {
                // 64 字节内没有换行：不是规范行，找到行尾后走通用路径
                // （区间以 '\n' 结尾，一定能找到）。
                newline = cursor + 64;
                while (true) {
                    const std::uint64_t mask = byte_mask64(
                        _mm256_loadu_si256(
                            reinterpret_cast<const __m256i*>(newline)),
                        _mm256_loadu_si256(
                            reinterpret_cast<const __m256i*>(newline + 32)),
                        newline_v);
                    if (mask != 0U) {
                        newline += std::countr_zero(mask);
                        break;
                    }
                    newline += 64;
                }
            }
            std::string_view text(cursor,
                                  static_cast<std::size_t>(newline - cursor));
            if (!text.empty() && text.back() == '\r') {
                text.remove_suffix(1);
            }
            if (text.empty()) {
                ++blank;
            } else {
                if (rows == capacity) [[unlikely]] {
                    reserve_rows(chunk, rows * 2U);
                    capacity = chunk.text_offset.size();
                    text_offset = chunk.text_offset.data();
                    text_length = chunk.text_length.data();
                    keys = chunk.keys.data();
                    endpoints = chunk.endpoints.data();
                }
                chunk.rows = rows;
                physical_line_ = first_line + (rows - first_row) + blank;
                parse_generic(text, chunk);
                rows = chunk.rows;
            }
            cursor = newline + 1;
        }
        chunk.rows = rows;
        physical_line_ = first_line + (rows - first_row) + blank;
    };
    if (bucketed_) {
        rows_of.template operator()<true>();
    } else {
        rows_of.template operator()<false>();
    }
}
#pragma GCC pop_options
#endif

void RequestChunkReader::parse_generic(std::string_view line,
                                       RequestChunk& chunk) {
    // 与原 RequestCsvReader 逐行解析完全相同：先试旧快路径（例如 4～5 位
    // 或带前导零的坐标），再按逗号或引号字段切分后完整校验。
    const std::size_t row = chunk.rows;
    const auto store = [&](Node from, Node to) {
        const RequestEndpoints request{.from_x = architecture_.x_of(from.inst),
                                       .from_y = architecture_.y_of(from.inst),
                                       .to_x = architecture_.x_of(to.inst),
                                       .to_y = architecture_.y_of(to.inst),
                                       .from_port = from.port,
                                       .to_port = to.port};
        if (bucketed_) {
            store_request<true>(chunk, row, request);
        } else {
            store_request<false>(chunk, row, request);
        }
    };
    Node from;
    Node to;
    const char* const begin = line.data();
    const char* const end = begin + line.size();
    const char* separator = nullptr;
    const char* stop = nullptr;
    if (line.size() <= std::numeric_limits<std::uint8_t>::max() &&
        architecture_.try_parse_pin_until(begin, end, ',', from, separator) &&
        separator != end &&
        architecture_.try_parse_pin_until(separator + 1, end, ',', to, stop) &&
        stop == end) {
        store(from, to);
        chunk.text_offset[row] = static_cast<std::uint32_t>(begin - data());
        chunk.text_length[row] = static_cast<std::uint8_t>(line.size());
        chunk.rows = row + 1U;
        return;
    }
    std::string_view from_text;
    std::string_view to_text;
    const std::size_t comma = line.find(',');
    if (comma != std::string_view::npos &&
        line.find(',', comma + 1U) == std::string_view::npos &&
        !contains_quote(line)) {
        from_text = line.substr(0, comma);
        to_text = line.substr(comma + 1U);
    } else {
        if (!split_csv_fields(line, fields_, decoded_)) {
            fail("unterminated quoted field");
        }
        if (fields_.size() != 2U) {
            fail("expected 2 fields, found " + std::to_string(fields_.size()));
        }
        from_text = fields_[0];
        to_text = fields_[1];
    }
    try {
        from = architecture_.parse_pin(from_text);
        to = architecture_.parse_pin(to_text);
    } catch (const DataError& error) {
        fail(error.what());
    }
    store(from, to);
    chunk.text_offset[row] = 0;  // 不用；写出的原文预取读到它
    chunk.text_length[row] = 0;
    chunk.generic.emplace_back(std::string(from_text), std::string(to_text));
    chunk.rows = row + 1U;
}

bool RequestChunkReader::next_chunk(RequestChunk& chunk) {
    chunk.rows = 0;
    chunk.generic.clear();
    chunk.bucketed = bucketed_;
    if (bucketed_) {
        chunk.buckets.resize(buckets_.bucket_count());
        for (RequestBucket& bucket : chunk.buckets) {
            bucket.clear();
        }
    }
    while (true) {
        if (!pending_) {
            if (eof_) {
                if (begin_ == end_) {
                    return false;
                }
            } else {
                relocate();
                fill();
            }
        }
        pending_ = false;
        if (begin_ == end_) {
            if (eof_) {
                return false;
            }
            continue;
        }
        std::size_t limit = 0;
        if (eof_) {
            // 末行没有换行符时补一个（读取区之后有余量）。
            if (data()[end_ - 1U] != '\n') {
                data()[end_++] = '\n';
            }
            limit = end_;
        } else {
            const void* last = ::memrchr(data() + begin_, '\n', end_ - begin_);
            if (last == nullptr) {
                continue;  // 还没有完整的行：搬到前面再读
            }
            limit = static_cast<std::size_t>(static_cast<const char*>(last) -
                                             data()) +
                    1U;
        }
        chunk.text = data();
        parse_lines(begin_, limit, chunk);
        begin_ = limit;
        if (chunk.rows != 0U) {
            return true;
        }
    }
}

void RequestChunkReader::fail(std::string_view message) const {
    throw DataError(origin_ + ':' + std::to_string(physical_line_) + ": " +
                    std::string(message));
}

void write_csv_field(std::ostream& output, std::string_view value) {
    const bool quote = value.find_first_of(",\"\r\n") != std::string_view::npos;
    if (!quote) {
        output << value;
        return;
    }
    output.put('"');
    for (const char character : value) {
        if (character == '"') {
            output.put('"');
        }
        output.put(character);
    }
    output.put('"');
}

ResultCsvWriter::ResultCsvWriter(const std::filesystem::path& path, bool direct,
                                 std::size_t buffer_bytes)
    : path_(path), buffer_bytes_(buffer_bytes) {
    // 一次 flush 之后必须放得下整个暂存区；按 O_DIRECT 块对齐。
    if (buffer_bytes_ < kIoAlignment * 16U ||
        buffer_bytes_ % kIoAlignment != 0U) {
        throw std::invalid_argument(
            "output buffer must be a multiple of 4 KiB, at least 64 KiB");
    }
    storage_ = ImageBuffer(buffer_bytes_ + kIoAlignment);
    fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0666);
    if (fd_ < 0) {
        throw DataError(path_.string() + ": cannot open output CSV");
    }
    direct_ = direct && enable_direct(fd_);
}

ResultCsvWriter::~ResultCsvWriter() {
    if (!closed_) {
        try {
            close();
        } catch (...) {
        }
    }
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

void ResultCsvWriter::write_header() { append("From,To,Delay\n"); }

void ResultCsvWriter::write_row(std::string_view from, std::string_view to,
                                TotalDelay delay) {
    drain(true);
    const std::size_t needed = from.size() + to.size() + 1U + kRowSuffixBytes;
    if (needed > buffer_bytes_ - used_) {
        flush(false);
    }
    if (needed > buffer_bytes_ - used_) {
        // 超长行（例如极多前导零）：直接写出，不经固定缓冲。
        flush(true);
        disable_direct();
        char suffix[kRowSuffixBytes];
        char* end = suffix;
        *end++ = ',';
        end = append_delay(end, delay);
        *end++ = '\n';
        write_out(from.data(), from.size());
        write_out(",", 1);
        write_out(to.data(), to.size());
        write_out(suffix, static_cast<std::size_t>(end - suffix));
        return;
    }
    char* output = data() + used_;
    std::memcpy(output, from.data(), from.size());
    output += from.size();
    *output++ = ',';
    std::memcpy(output, to.data(), to.size());
    output += to.size();
    *output++ = ',';
    output = append_delay(output, delay);
    *output++ = '\n';
    used_ = static_cast<std::size_t>(output - data());
}

void ResultCsvWriter::write_chunk(const RequestChunk& chunk,
                                  std::span<const TotalDelay> delays) {
    if (delays.size() < chunk.rows) {
        throw std::logic_error("write_chunk: missing delays");
    }
    // 原文行最长 255 字节，加上后缀后不超过暂存区之后的余量。
    constexpr std::size_t kRowBound =
        std::numeric_limits<std::uint8_t>::max() + kRowSuffixBytes;
    static_assert(kRowBound <= sizeof(staging_) - kStagingBytes &&
                  kFixedCopyBytes <= sizeof(staging_) - kStagingBytes);
    // 热循环只用局部值：char 的存储可能与任何对象重叠，编译器否则每行都要
    // 重新装载 chunk 的各字段与 staged_。写入点只在 drain / write_row 前后
    // 与 staged_ 同步。
    const char* const text_base = chunk.text;
    const std::uint32_t* const offsets = chunk.text_offset.data();
    const std::uint8_t* const lengths = chunk.text_length.data();
    const TotalDelay* const values = delays.data();
    const std::size_t rows = chunk.rows;
    const std::size_t prefetch_rows =
        rows > kTextPrefetchRows ? rows - kTextPrefetchRows : 0U;
    char* output = staging_ + staged_;
    char* const staging_end = staging_ + kStagingBytes;
    std::size_t generic = 0;
    for (std::size_t row = 0; row < rows; ++row) {
        if (row < prefetch_rows) {
            prefetch_at(text_base, offsets[row + kTextPrefetchRows]);
        }
        const std::size_t length = lengths[row];
        if (length == 0U) [[unlikely]] {
            staged_ = static_cast<std::size_t>(output - staging_);
            const auto& [from, to] = chunk.generic[generic++];
            write_row(from, to, values[row]);
            output = staging_ + staged_;
            continue;
        }
        if (output >= staging_end) [[unlikely]] {
            staged_ = static_cast<std::size_t>(output - staging_);
            drain(false);
            output = staging_ + staged_;
        }
        const char* const text = text_base + offsets[row];
        if (length <= kFixedCopyBytes) [[likely]] {
            std::memcpy(output, text, kFixedCopyBytes);
        } else {
            std::memcpy(output, text, length);
        }
        output += length;
        *output++ = ',';
        output = append_delay_fast(output, values[row]);
        *output++ = '\n';
    }
    staged_ = static_cast<std::size_t>(output - staging_);
}

void ResultCsvWriter::drain(bool all) {
    if (staged_ == 0U) {
        return;
    }
    if (staged_ > buffer_bytes_ - used_) {
        flush(false);
    }
    char* const destination = data() + used_;
    std::size_t done = 0;
#if defined(__SSE2__)
    // 先用普通存储补到 64 字节对齐，再整 64 字节非临时存储；sfence 保证
    // 之后的 write(2) 看到这些字节。
    const std::size_t head = std::min(
        staged_,
        (64U - reinterpret_cast<std::uintptr_t>(destination) % 64U) % 64U);
    std::memcpy(destination, staging_, head);
    done = head;
    for (; done + 64U <= staged_; done += 64U) {
        for (std::size_t part = 0; part < 64U; part += 16U) {
            _mm_stream_si128(
                reinterpret_cast<__m128i*>(destination + done + part),
                _mm_loadu_si128(
                    reinterpret_cast<const __m128i*>(staging_ + done + part)));
        }
    }
    _mm_sfence();
#endif
    if (all) {
        std::memcpy(destination + done, staging_ + done, staged_ - done);
        done = staged_;
    }
    used_ += done;
    std::memmove(staging_, staging_ + done, staged_ - done);
    staged_ -= done;
}

void ResultCsvWriter::close() {
    if (closed_) {
        return;
    }
    closed_ = true;
    drain(true);
    flush(true);
    const int status = ::close(fd_);
    fd_ = -1;
    if (status != 0) {
        fail();
    }
}

void ResultCsvWriter::append(std::string_view text) {
    drain(true);
    if (text.size() > buffer_bytes_ - used_) {
        flush(false);
    }
    if (text.size() > buffer_bytes_ - used_) {
        flush(true);
        disable_direct();
        write_out(text.data(), text.size());
        return;
    }
    std::memcpy(data() + used_, text.data(), text.size());
    used_ += text.size();
}

void ResultCsvWriter::flush(bool final) {
    // O_DIRECT 只写整块，不足一块的尾部留到下次；收尾时去掉 O_DIRECT 再写。
    // write_out 中途退回普通写出时，done 之前的字节已经全部写出。
    std::size_t done = 0;
    if (direct_) {
        done = used_ / kIoAlignment * kIoAlignment;
        write_out(data(), done);
    }
    if ((!direct_ || final) && done < used_) {
        disable_direct();
        write_out(data() + done, used_ - done);
        done = used_;
    }
    std::memmove(data(), data() + done, used_ - done);
    used_ -= done;
}

void ResultCsvWriter::write_out(const char* bytes, std::size_t size) {
    while (size > 0U) {
        const ssize_t written = ::write(fd_, bytes, size);
        if (written > 0) {
            bytes += written;
            size -= static_cast<std::size_t>(written);
            continue;
        }
        if (written < 0 && errno == EINTR) {
            continue;
        }
        // 文件系统接受了 O_DIRECT 打开但拒绝这次写出：退回普通写出重试。
        if (written < 0 && errno == EINVAL && direct_) {
            disable_direct();
            continue;
        }
        fail();
    }
}

void ResultCsvWriter::disable_direct() {
    if (!direct_) {
        return;
    }
    const int flags = ::fcntl(fd_, F_GETFL);
    if (flags < 0 || ::fcntl(fd_, F_SETFL, flags & ~kDirectFlag) != 0) {
        fail();
    }
    direct_ = false;
}

void ResultCsvWriter::fail() const {
    throw DataError(path_.string() + ": failed while writing output CSV");
}

}  // namespace vtr_exact
