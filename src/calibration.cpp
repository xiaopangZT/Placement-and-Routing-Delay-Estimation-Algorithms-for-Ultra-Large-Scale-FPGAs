#include "vtr_exact/calibration.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <utility>

namespace vtr_exact {
namespace {

// Only occupied groups need fitting storage. Row order within a group is
// stable, including median ties, so repeated builds have identical results.
struct Groups {
    std::vector<std::size_t> rows;
    std::vector<std::size_t> offsets{0};
    std::vector<std::uint32_t> keys;
    std::vector<std::size_t> row_group;
    std::vector<double> values;

    template <typename Key>
    Groups(std::span<const CalibrationSample> samples, Key key) {
        rows.resize(samples.size());
        row_group.resize(samples.size());
        std::iota(rows.begin(), rows.end(), 0U);
        std::stable_sort(rows.begin(), rows.end(), [&](auto a, auto b) {
            return key(samples[a]) < key(samples[b]);
        });
        for (std::size_t i = 0; i < rows.size(); ++i) {
            const auto k = key(samples[rows[i]]);
            if (keys.empty() || keys.back() != k) {
                if (!keys.empty()) {
                    offsets.push_back(i);
                }
                keys.push_back(static_cast<std::uint32_t>(k));
            }
            row_group[rows[i]] = keys.size() - 1;
        }
        if (!keys.empty()) {
            offsets.push_back(rows.size());
        }
        values.resize(keys.size(), 0);
    }
};

using WeightedValue = std::pair<double, double>;

double statistic(std::vector<WeightedValue>& values,
                 CalibrationStatistic kind) {
    if (values.empty()) {
        return 0;
    }
    if (kind == CalibrationStatistic::kMean) {
        double sum = 0;
        for (const auto& value : values) {
            sum += value.first;
        }
        return sum / static_cast<double>(values.size());
    }
    std::sort(values.begin(), values.end());
    double weight = 0;
    for (const auto& value : values) {
        weight += value.second;
    }
    const auto quantile = [&](double fraction) {
        double cumulative = 0;
        for (const auto& value : values) {
            cumulative += value.second;
            if (cumulative >= weight * fraction) {
                return value.first;
            }
        }
        return values.back().first;
    };
    const double median = quantile(0.5);
    if (kind == CalibrationStatistic::kRelativeMedian || values.size() < 3) {
        return median;
    }
    // kScore：在加权分位点上评估官方得分目标；大组按固定步长抽样评估，
    // 结果只依赖排序后的数据，保持确定性。并列时取最接近中位数者。
    constexpr std::size_t kMaximumEvaluated = 4096;
    const std::size_t stride =
        std::max<std::size_t>(1, values.size() / kMaximumEvaluated);
    const auto objective = [&](double offset) {
        double total = 0;
        for (std::size_t index = 0; index < values.size(); index += stride) {
            const auto& [value, inverse_truth] = values[index];
            total +=
                1.0 - std::tanh(4.0 * std::abs(value - offset) * inverse_truth);
        }
        return total;
    };
    double best = median;
    double best_score = objective(median);
    for (int step = 2; step <= 18; ++step) {
        const double candidate = quantile(step * 0.05);
        const double score = objective(candidate);
        if (score > best_score + 1e-12 ||
            (std::abs(score - best_score) <= 1e-12 &&
             std::abs(candidate - median) < std::abs(best - median))) {
            best = candidate;
            best_score = score;
        }
    }
    return best;
}

CalibrationTables empty_tables(std::size_t ports) {
    if (ports == 0 || ports >= kInvalidPortId ||
        ports * ports > std::numeric_limits<std::uint32_t>::max() /
                            kCalibrationCellsPerPair) {
        throw DataError("calibration port dimensions are invalid");
    }
    const auto pairs = ports * ports;
    return {
        std::vector<std::int16_t>(pairs, kMissingCalibration),
        std::vector<std::int16_t>(pairs * kCalibrationDirectionCount,
                                  kMissingCalibration),
        std::vector<std::int16_t>(pairs * kCalibrationCellsPerPair,
                                  kMissingCalibration),
        std::vector<std::int16_t>(kLocationTableSize, kMissingCalibration),
        std::vector<std::int16_t>(kObstacleTableSize, kMissingCalibration),
        std::vector<std::int16_t>(kShapeTableSize, kMissingCalibration),
        std::vector<std::int16_t>(kShapeModuloTableSize, kMissingCalibration)};
}

double residual(const CalibrationSample& sample) {
    return static_cast<double>(sample.expected) - sample.base;
}

}  // namespace

CalibrationClasses calibration_classes(const Architecture& architecture) {
    // Keys come from topology, not port spelling or lane numbers. Keep both
    // incoming and outgoing Net signatures for architectures with mixed roles.
    CalibrationClasses result;
    std::map<std::vector<int>, std::uint32_t> ids;
    for (std::size_t p = 0; p < architecture.port_count(); ++p) {
        const auto port = static_cast<PortId>(p);
        std::vector<int> key{architecture.outgoing_arcs(port).empty() ? 0 : 1,
                             architecture.incoming_arcs(port).empty() ? 0 : 1};
        std::vector<std::array<int, 3>> signatures;
        for (const auto& net : architecture.nets()) {
            if (net.from == port) {
                signatures.push_back({1, net.delta_x, net.delta_y});
            }
            if (net.to == port) {
                signatures.push_back({2, net.delta_x, net.delta_y});
            }
        }
        std::sort(signatures.begin(), signatures.end());
        for (const auto& signature : signatures) {
            key.insert(key.end(), signature.begin(), signature.end());
        }
        const auto [it, inserted] =
            ids.emplace(key, static_cast<std::uint32_t>(ids.size()));
        (void)inserted;
        result.ports.push_back(it->second);
    }
    result.count = ids.size();
    return result;
}

std::size_t calibration_coordinate(int dx, int dy) {
    return calibration_direction_index(dx, dy) *
               kCalibrationDistanceBucketCount +
           calibration_distance_bucket(static_cast<int>(
               std::max(std::abs(static_cast<std::int64_t>(dx)),
                        std::abs(static_cast<std::int64_t>(dy)))));
}

CalibrationSample calibration_sample(
    const Architecture& architecture, const CalibrationClasses& classes,
    Node from, Node to, TotalDelay base, TotalDelay expected,
    std::span<const std::uint16_t> location_codes,
    std::span<const std::uint16_t> block_flags) {
    const auto pair =
        static_cast<std::size_t>(from.port) * architecture.port_count() +
        to.port;
    const auto shared_pair =
        static_cast<std::size_t>(classes.ports[from.port]) * classes.count +
        classes.ports[to.port];
    const auto coordinate =
        calibration_coordinate(static_cast<int>(architecture.x_of(to.inst)) -
                                   architecture.x_of(from.inst),
                               static_cast<int>(architecture.y_of(to.inst)) -
                                   architecture.y_of(from.inst));
    const std::uint16_t none =
        pack_location_code(0, 4, kLocationSideNone, kLocationNoBlock);
    const std::uint16_t from_code =
        from.inst < location_codes.size() ? location_codes[from.inst] : none;
    const std::uint16_t to_code =
        to.inst < location_codes.size() ? location_codes[to.inst] : none;
    const int dx = static_cast<int>(architecture.x_of(to.inst)) -
                   architecture.x_of(from.inst);
    const int dy = static_cast<int>(architecture.y_of(to.inst)) -
                   architecture.y_of(from.inst);
    return {static_cast<std::uint32_t>(pair),
            static_cast<std::uint32_t>(shared_pair * kCalibrationCellsPerPair +
                                       coordinate),
            static_cast<std::uint32_t>(pair * kCalibrationCellsPerPair +
                                       coordinate),
            location_calibration_key(from_code, to_code),
            location_coarse_key(from_code, to_code),
            obstacle_calibration_key(from_code, to_code, block_flags),
            shape_calibration_key(dx, dy),
            shape_mod_calibration_key(dx, dy),
            base,
            expected};
}

unsigned calibration_partition(const Architecture& architecture, Node from,
                               Node to) {
    std::uint64_t hash = 14695981039346656037ULL;
    for (const Node node : {from, to}) {
        for (const char c : architecture.format_pin(node)) {
            hash = (hash ^ static_cast<unsigned char>(c)) * 1099511628211ULL;
        }
        hash *= 1099511628211ULL;  // NUL delimiter
    }
    return static_cast<unsigned>(hash % 100U);
}

std::int16_t quantize_calibration(double value) {
    if (!std::isfinite(value)) {
        throw DataError("non-finite calibration correction");
    }
    return static_cast<std::int16_t>(std::round(std::clamp(
        value, static_cast<double>(kMissingCalibration) + 1,
        static_cast<double>(std::numeric_limits<std::int16_t>::max()))));
}

TotalDelay calibrated_delay(TotalDelay base, std::int32_t correction) {
    const auto value = static_cast<std::int64_t>(base) + correction;
    return static_cast<TotalDelay>(std::clamp<std::int64_t>(
        value, 0, std::numeric_limits<TotalDelay>::max()));
}

std::vector<std::int16_t> distance_table_in_image_order(
    std::span<const std::int16_t> distance) {
    if (distance.size() % kCalibrationCellsPerPair != 0) {
        throw DataError("distance calibration table has a partial pair");
    }
    std::vector<std::int16_t> result(distance.size());
    const std::size_t pairs = distance.size() / kCalibrationCellsPerPair;
    for (std::size_t pair = 0; pair < pairs; ++pair) {
        for (std::size_t direction = 0; direction < kCalibrationDirectionCount;
             ++direction) {
            for (std::size_t bucket = 0;
                 bucket < kCalibrationDistanceBucketCount; ++bucket) {
                result[distance_calibration_slot(pair, direction, bucket)] =
                    distance[pair * kCalibrationCellsPerPair +
                             direction * kCalibrationDistanceBucketCount +
                             bucket];
            }
        }
    }
    return result;
}

void replace_calibration(std::vector<std::uint8_t>& image,
                         const CalibrationTables& tables) {
    if (image.size() < kLookaheadHeaderBytes) {
        throw DataError("truncated calibration image header");
    }
    std::uint32_t ports = 0;
    for (unsigned byte = 0; byte < 4; ++byte) {
        ports |= static_cast<std::uint32_t>(image[24 + byte]) << (byte * 8);
    }
    const auto pairs = static_cast<std::uint64_t>(ports) * ports;
    if (ports == 0 || ports >= kInvalidPortId || tables.pair.size() != pairs ||
        tables.direction.size() != pairs * kCalibrationDirectionCount ||
        tables.distance.size() != pairs * kCalibrationCellsPerPair ||
        tables.location.size() != kLocationTableSize ||
        tables.obstacle.size() != kObstacleTableSize ||
        tables.shape.size() != kShapeTableSize ||
        tables.shape_mod.size() != kShapeModuloTableSize) {
        throw DataError("calibration table dimensions differ from image");
    }
    const auto count = tables.pair.size() + tables.direction.size() +
                       tables.distance.size() + tables.location.size() +
                       tables.obstacle.size() + tables.shape.size() +
                       tables.shape_mod.size();
    if (image.size() < kLookaheadHeaderBytes ||
        count > (image.size() - kLookaheadHeaderBytes) / 2) {
        throw DataError("calibration payload does not fit image");
    }
    std::size_t offset = image.size() - count * 2;
    const std::vector<std::int16_t> distance =
        distance_table_in_image_order(tables.distance);
    for (const auto* table :
         {&tables.pair, &tables.direction, &distance, &tables.location,
          &tables.obstacle, &tables.shape, &tables.shape_mod}) {
        for (const auto value : *table) {
            const auto bits = static_cast<std::uint16_t>(value);
            image[offset++] = static_cast<std::uint8_t>(bits & 0xFFU);
            image[offset++] = static_cast<std::uint8_t>(bits >> 8U);
        }
    }
    const auto checksum = lookahead_checksum(
        std::span<const std::uint8_t>(image).subspan(kLookaheadHeaderBytes));
    for (unsigned byte = 0; byte < 8; ++byte) {
        image[64 + byte] = static_cast<std::uint8_t>(checksum >> (byte * 8));
    }
}

std::int16_t calibration_value(const CalibrationTables& tables,
                               std::size_t cell) {
    if (tables.distance[cell] != kMissingCalibration) {
        return tables.distance[cell];
    }
    const auto direction = cell / kCalibrationDistanceBucketCount;
    if (tables.direction[direction] != kMissingCalibration) {
        return tables.direction[direction];
    }
    const auto pair = direction / kCalibrationDirectionCount;
    return tables.pair[pair] == kMissingCalibration ? 0 : tables.pair[pair];
}

std::int32_t calibration_correction(const CalibrationTables& tables,
                                    const CalibrationSample& sample) {
    std::int32_t value = calibration_value(tables, sample.cell);
    const auto add = [&](const std::vector<std::int16_t>& table,
                         std::uint32_t key) {
        if (key < table.size() && table[key] != kMissingCalibration) {
            value += table[key];
        }
    };
    add(tables.location, sample.location);
    add(tables.obstacle, sample.obstacle);
    add(tables.shape, sample.shape);
    add(tables.shape_mod, sample.shape_mod);
    return value;
}

std::int16_t calibration_value(const CalibrationTables& tables,
                               const CalibrationSample& sample) {
    return quantize_calibration(
        static_cast<double>(calibration_correction(tables, sample)));
}

void fit_extra_calibration(std::span<const CalibrationSample> input,
                           CalibrationTables& tables, unsigned features,
                           double lambda) {
    if (!std::isfinite(lambda) || lambda < 0) {
        throw DataError("invalid extra calibration smoothing");
    }
    if (tables.location.size() != kLocationTableSize ||
        tables.obstacle.size() != kObstacleTableSize ||
        tables.shape.size() != kShapeTableSize ||
        tables.shape_mod.size() != kShapeModuloTableSize) {
        throw DataError("extra calibration tables are missing");
    }
    std::vector<CalibrationSample> samples;
    samples.reserve(input.size());
    for (const auto& sample : input) {
        if (sample.expected == 0) {
            continue;
        }
        CalibrationSample remaining = sample;
        remaining.base = calibrated_delay(
            sample.base, calibration_value(tables, sample.cell));
        samples.push_back(remaining);
    }

    std::vector<WeightedValue> scratch;
    const auto apply = [&](std::vector<std::int16_t>& table, auto key_of,
                           auto keep, const std::vector<double>* prior,
                           auto prior_of) {
        Groups groups(samples, key_of);
        for (std::size_t g = 0; g < groups.keys.size(); ++g) {
            const auto key = groups.keys[g];
            if (key >= table.size() || !keep(key)) {
                continue;
            }
            scratch.clear();
            for (auto i = groups.offsets[g]; i < groups.offsets[g + 1]; ++i) {
                const auto& sample = samples[groups.rows[i]];
                scratch.emplace_back(residual(sample), 1.0 / sample.expected);
            }
            const auto n = static_cast<double>(scratch.size());
            double fitted =
                statistic(scratch, CalibrationStatistic::kRelativeMedian);
            if (prior != nullptr) {
                const auto parent = prior_of(key, samples, groups, g);
                fitted =
                    (n * fitted + lambda * (*prior)[parent]) / (n + lambda);
            } else {
                fitted = fitted * n / (n + lambda);
            }
            table[key] = quantize_calibration(fitted);
        }
        for (auto& sample : samples) {
            const auto key = static_cast<std::uint32_t>(key_of(sample));
            if (key < table.size() && table[key] != kMissingCalibration) {
                sample.base = calibrated_delay(sample.base, table[key]);
            }
        }
    };

    if (features & kExtraCalibrationLocation) {
        std::vector<double> coarse(kLocationEdgeBuckets * kLocationEdgeBuckets *
                                       kLocationSideCount * kLocationSideCount,
                                   0);
        Groups coarse_groups(
            samples, [](const auto& sample) { return sample.location_coarse; });
        for (std::size_t g = 0; g < coarse_groups.keys.size(); ++g) {
            const auto key = coarse_groups.keys[g];
            if (key >= coarse.size()) {
                continue;
            }
            scratch.clear();
            for (auto i = coarse_groups.offsets[g];
                 i < coarse_groups.offsets[g + 1]; ++i) {
                const auto& sample = samples[coarse_groups.rows[i]];
                scratch.emplace_back(residual(sample), 1.0 / sample.expected);
            }
            const auto n = static_cast<double>(scratch.size());
            coarse[key] =
                statistic(scratch, CalibrationStatistic::kRelativeMedian) * n /
                (n + lambda);
        }
        apply(
            tables.location, [](const auto& sample) { return sample.location; },
            [](std::uint32_t) { return true; }, &coarse,
            [&](std::uint32_t, const auto&, const Groups& groups,
                std::size_t g) {
                const auto& sample = samples[groups.rows[groups.offsets[g]]];
                return sample.location_coarse < coarse.size()
                           ? sample.location_coarse
                           : 0U;
            });
    }
    if (features & kExtraCalibrationObstacle) {
        apply(
            tables.obstacle, [](const auto& sample) { return sample.obstacle; },
            [](std::uint32_t key) { return key != 0; }, nullptr,
            [](std::uint32_t, const auto&, const Groups&, std::size_t) {
                return 0U;
            });
    }
    if (features & kExtraCalibrationShape) {
        apply(
            tables.shape, [](const auto& sample) { return sample.shape; },
            [](std::uint32_t) { return true; }, nullptr,
            [](std::uint32_t, const auto&, const Groups&, std::size_t) {
                return 0U;
            });
        apply(
            tables.shape_mod,
            [](const auto& sample) { return sample.shape_mod; },
            [](std::uint32_t key) { return key != kSkipExtraKey; }, nullptr,
            [](std::uint32_t, const auto&, const Groups&, std::size_t) {
                return 0U;
            });
    }
}

CalibrationTables fit_calibration(std::span<const CalibrationSample> input,
                                  const CalibrationClasses& classes,
                                  CalibrationOptions options) {
    if (options.extra_features != 0) {
        auto inner = options;
        inner.extra_features = 0;
        auto result = fit_calibration(input, classes, inner);
        fit_extra_calibration(input, result, options.extra_features,
                              options.cell_lambda);
        return result;
    }
    if (!std::isfinite(options.legacy_weight) || options.legacy_weight < 0 ||
        options.legacy_weight > 1) {
        throw DataError("invalid legacy calibration blend weight");
    }
    if (options.legacy_weight != 0) {
        auto unfused = options;
        unfused.legacy_weight = 0;
        auto result = fit_calibration(input, classes, unfused);
        const auto legacy = fit_legacy_calibration(input, classes.ports.size());
        for (std::size_t i = 0; i < result.distance.size(); ++i) {
            result.distance[i] = quantize_calibration(
                (1 - options.legacy_weight) * result.distance[i] +
                options.legacy_weight * calibration_value(legacy, i));
        }
        return result;
    }
    if (options.refine_legacy) {
        const auto legacy = fit_legacy_calibration(input, classes.ports.size());
        std::vector<CalibrationSample> residual_samples(input.begin(),
                                                        input.end());
        for (auto& sample : residual_samples) {
            sample.base = calibrated_delay(
                sample.base, calibration_value(legacy, sample.cell));
        }
        auto raw = options;
        raw.refine_legacy = false;
        auto result = fit_calibration(residual_samples, classes, raw);
        for (std::size_t i = 0; i < result.distance.size(); ++i) {
            result.distance[i] = quantize_calibration(
                double(result.distance[i]) + calibration_value(legacy, i));
        }
        return result;
    }
    auto tables = empty_tables(classes.ports.size());
    if (classes.count == 0 || classes.count > classes.ports.size() ||
        !std::isfinite(options.pair_lambda) || options.pair_lambda < 0 ||
        !std::isfinite(options.cell_lambda) || options.cell_lambda < 0) {
        throw DataError("invalid calibration classes or smoothing");
    }
    for (const auto c : classes.ports) {
        if (c >= classes.count) {
            throw DataError("calibration class is out of range");
        }
    }
    const auto shared_size =
        classes.count * classes.count * kCalibrationCellsPerPair;
    std::vector<CalibrationSample> samples;
    samples.reserve(input.size());
    for (const auto& s : input) {
        if (s.pair >= tables.pair.size() || s.cell >= tables.distance.size() ||
            s.cell / kCalibrationCellsPerPair != s.pair ||
            s.shared >= shared_size) {
            throw DataError("calibration sample index is out of range");
        }
        const auto source_class = classes.ports[s.pair / classes.ports.size()];
        const auto target_class = classes.ports[s.pair % classes.ports.size()];
        if (s.shared != (source_class * classes.count + target_class) *
                                kCalibrationCellsPerPair +
                            s.cell % kCalibrationCellsPerPair) {
            throw DataError(
                "calibration sample class disagrees with its ports");
        }
        if (s.expected != 0) {
            samples.push_back(s);
        }
    }
    std::array<Groups, 3> groups{
        Groups(samples, [](const auto& s) { return s.shared; }),
        Groups(samples, [](const auto& s) { return s.pair; }),
        Groups(samples, [](const auto& s) { return s.cell; })};
    Groups geometry(samples, [](const auto& s) {
        return s.cell % kCalibrationCellsPerPair;
    });
    std::vector<double> geometry_prior(kCalibrationCellsPerPair, 0);
    std::vector<WeightedValue> scratch;
    for (unsigned round = 0; round < 3; ++round) {
        for (std::size_t layer = 0; layer < groups.size(); ++layer) {
            if (layer == 0) {
                // Sparse class/geometry groups borrow from all port classes at
                // the SAME direction and distance, after removing port/fine
                // effects. Never replace a short-distance prior by a long one.
                for (std::size_t g = 0; g < geometry.keys.size(); ++g) {
                    scratch.clear();
                    for (auto i = geometry.offsets[g];
                         i < geometry.offsets[g + 1]; ++i) {
                        const auto row = geometry.rows[i];
                        scratch.emplace_back(
                            residual(samples[row]) -
                                groups[1].values[groups[1].row_group[row]] -
                                groups[2].values[groups[2].row_group[row]],
                            1.0 / samples[row].expected);
                    }
                    geometry_prior[geometry.keys[g]] =
                        statistic(scratch, options.statistic);
                }
            }
            auto& group = groups[layer];
            const double lambda = layer == 1   ? options.pair_lambda
                                  : layer == 2 ? options.cell_lambda
                                               : 0;
            for (std::size_t g = 0; g < group.keys.size(); ++g) {
                scratch.clear();
                for (auto i = group.offsets[g]; i < group.offsets[g + 1]; ++i) {
                    const auto row = group.rows[i];
                    double value = residual(samples[row]);
                    for (std::size_t other = 0; other < groups.size();
                         ++other) {
                        if (other != layer) {
                            value -= groups[other]
                                         .values[groups[other].row_group[row]];
                        }
                    }
                    scratch.emplace_back(value, 1.0 / samples[row].expected);
                }
                const auto n = static_cast<double>(scratch.size());
                const auto fitted = statistic(scratch, options.statistic);
                group.values[g] =
                    layer == 0
                        ? (n * fitted +
                           options.cell_lambda *
                               geometry_prior[group.keys[g] %
                                              kCalibrationCellsPerPair]) /
                              (n + options.cell_lambda)
                        : fitted * n / (n + lambda);
            }
        }
    }

    // The global same-geometry prior also supplies unobserved class cells.
    // If the geometry itself has no observations, keep a zero shared effect.
    std::vector<double> shared(shared_size);
    for (std::size_t i = 0; i < shared.size(); ++i) {
        shared[i] = geometry_prior[i % kCalibrationCellsPerPair];
    }
    for (std::size_t g = 0; g < groups[0].keys.size(); ++g) {
        shared[groups[0].keys[g]] = groups[0].values[g];
    }
    std::vector<double> pair(tables.pair.size(), 0);
    for (std::size_t g = 0; g < groups[1].keys.size(); ++g) {
        pair[groups[1].keys[g]] = groups[1].values[g];
    }
    std::size_t fine = 0;
    const auto ports = classes.ports.size();
    for (std::size_t p = 0; p < pair.size(); ++p) {
        const auto shared_pair =
            classes.ports[p / ports] * classes.count + classes.ports[p % ports];
        for (std::size_t c = 0; c < kCalibrationCellsPerPair; ++c) {
            const auto cell = p * kCalibrationCellsPerPair + c;
            double value =
                shared[shared_pair * kCalibrationCellsPerPair + c] + pair[p];
            if (fine < groups[2].keys.size() && groups[2].keys[fine] == cell) {
                value += groups[2].values[fine++];
            }
            tables.distance[cell] = quantize_calibration(value);
        }
    }
    // Pair/direction slots remain sentinels, preserving the v3 fallback ABI.
    return tables;
}

CalibrationTables fit_legacy_calibration(
    std::span<const CalibrationSample> samples, std::size_t ports) {
    auto tables = empty_tables(ports);
    for (const auto& s : samples) {
        if (s.pair >= tables.pair.size() || s.cell >= tables.distance.size() ||
            s.cell / kCalibrationCellsPerPair != s.pair) {
            throw DataError("legacy calibration sample index is out of range");
        }
    }
    std::array<Groups, 3> groups{
        Groups(samples, [](const auto& s) { return s.pair; }),
        Groups(samples,
               [](const auto& s) {
                   return s.cell / kCalibrationDistanceBucketCount;
               }),
        Groups(samples, [](const auto& s) { return s.cell; })};
    const std::array<unsigned, 3> thresholds{1, 4, 15};
    const std::array<std::vector<std::int16_t>*, 3> outputs{
        &tables.pair, &tables.direction, &tables.distance};
    for (std::size_t layer = 0; layer < groups.size(); ++layer) {
        const auto& group = groups[layer];
        for (std::size_t g = 0; g < group.keys.size(); ++g) {
            std::int64_t sum = 0;
            std::int64_t count = 0;
            for (auto i = group.offsets[g]; i < group.offsets[g + 1]; ++i) {
                const auto& s = samples[group.rows[i]];
                if (s.cell % kCalibrationCellsPerPair == 0) {
                    continue;  // Original builder skips every same-site row.
                }
                sum += static_cast<std::int64_t>(s.expected) - s.base;
                ++count;
            }
            if (count >= thresholds[layer]) {
                // Match the original signed integer rounding exactly.
                const auto rounded = sum >= 0 ? (sum + count / 2) / count
                                              : (sum - count / 2) / count;
                outputs[layer]->at(group.keys[g]) =
                    quantize_calibration(static_cast<double>(rounded));
            }
        }
    }
    return tables;
}

}  // namespace vtr_exact
