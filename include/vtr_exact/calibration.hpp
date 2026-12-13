#pragma once

// Offline calibration only; the fitted model is folded into the lookahead
// image tables.
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "vtr_exact/architecture.hpp"
#include "vtr_exact/lookahead_format.hpp"

namespace vtr_exact {

inline constexpr std::size_t kCalibrationCellsPerPair =
    kCalibrationDirectionCount * kCalibrationDistanceBucketCount;

inline constexpr unsigned kExtraCalibrationLocation = 1U;
inline constexpr unsigned kExtraCalibrationObstacle = 2U;
inline constexpr unsigned kExtraCalibrationShape = 4U;
inline constexpr unsigned kExtraCalibrationAll = kExtraCalibrationLocation |
                                                 kExtraCalibrationObstacle |
                                                 kExtraCalibrationShape;

struct CalibrationClasses {
    std::vector<std::uint32_t> ports;
    std::size_t count{};
};

struct CalibrationSample {
    std::uint32_t pair{};
    std::uint32_t shared{};
    std::uint32_t cell{};
    std::uint32_t location{};
    std::uint32_t location_coarse{};
    std::uint32_t obstacle{};
    std::uint32_t shape{};
    std::uint32_t shape_mod{kSkipExtraKey};
    TotalDelay base{};
    TotalDelay expected{};
};

// kScore 直接最大化官方单点得分 Σ(1 - tanh(4·|r - δ| / 真值))，
// 在若干加权分位点候选中取最优；kRelativeMedian 为其 L1 近似。
enum class CalibrationStatistic { kMean, kRelativeMedian, kScore };

// Selected on exact-label validation sets whose source pins are disjoint from
// the training data (task_doc/optimization_plan.md). The per-cell legacy mean
// fit does not transfer to port pairs absent from the public answers, so the
// production model is the hierarchical class/pair/cell fit alone.
struct CalibrationOptions {
    CalibrationStatistic statistic = CalibrationStatistic::kRelativeMedian;
    double pair_lambda = 16;
    double cell_lambda = 16;
    double legacy_weight = 0;  // Blend weight of the legacy per-cell mean fit.
    bool refine_legacy = false;
    unsigned extra_features = kExtraCalibrationAll;
};

struct CalibrationTables {
    std::vector<std::int16_t> pair;
    std::vector<std::int16_t> direction;
    std::vector<std::int16_t> distance;
    std::vector<std::int16_t> location;
    std::vector<std::int16_t> obstacle;
    std::vector<std::int16_t> shape;
    std::vector<std::int16_t> shape_mod;
};

[[nodiscard]] CalibrationClasses calibration_classes(
    const Architecture& architecture);
[[nodiscard]] std::size_t calibration_coordinate(int dx, int dy);
[[nodiscard]] CalibrationSample calibration_sample(
    const Architecture& architecture, const CalibrationClasses& classes,
    Node from, Node to, TotalDelay base, TotalDelay expected,
    std::span<const std::uint16_t> location_codes = {},
    std::span<const std::uint16_t> block_flags = {});
// FNV-1a of canonical directed pin names, separated by NUL; [0,70),
// [70,85), [85,100) are train, validation, and test partitions.
[[nodiscard]] unsigned calibration_partition(const Architecture& architecture,
                                             Node from, Node to);
[[nodiscard]] CalibrationTables fit_calibration(
    std::span<const CalibrationSample> samples,
    const CalibrationClasses& classes, CalibrationOptions options = {});
void fit_extra_calibration(std::span<const CalibrationSample> samples,
                           CalibrationTables& tables,
                           unsigned features = kExtraCalibrationAll,
                           double lambda = 4);
[[nodiscard]] CalibrationTables fit_legacy_calibration(
    std::span<const CalibrationSample> samples, std::size_t port_count);
[[nodiscard]] std::int16_t calibration_value(const CalibrationTables& tables,
                                             std::size_t cell);
[[nodiscard]] std::int32_t calibration_correction(
    const CalibrationTables& tables, const CalibrationSample& sample);
[[nodiscard]] std::int16_t calibration_value(const CalibrationTables& tables,
                                             const CalibrationSample& sample);
[[nodiscard]] std::int16_t quantize_calibration(double value);
[[nodiscard]] TotalDelay calibrated_delay(TotalDelay base,
                                          std::int32_t correction);
// Reorder a direction-major distance table (cell = direction * 11 + bucket)
// into the image layout given by distance_calibration_slot().
[[nodiscard]] std::vector<std::int16_t> distance_table_in_image_order(
    std::span<const std::int16_t> distance);
// Replace just the calibration payload and its checksum. The caller must
// validate the original image with MapLookahead before passing it here.
void replace_calibration(std::vector<std::uint8_t>& image,
                         const CalibrationTables& tables);

}  // namespace vtr_exact
