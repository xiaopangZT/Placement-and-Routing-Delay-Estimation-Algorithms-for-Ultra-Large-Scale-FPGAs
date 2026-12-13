// Offline train/validation/test evaluation. Never linked into estimate.
#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <string>
#include <vector>

#include "vtr_exact/calibration.hpp"
#include "vtr_exact/csv.hpp"
#include "vtr_exact/lookahead.hpp"

namespace {
using namespace vtr_exact;

std::vector<std::uint8_t> read_image(const std::filesystem::path& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file || file.tellg() < 0) {
        throw DataError("cannot read " + path.string());
    }
    std::vector<std::uint8_t> result(static_cast<std::size_t>(file.tellg()));
    file.seekg(0);
    if (!file.read(reinterpret_cast<char*>(result.data()),
                   static_cast<std::streamsize>(result.size()))) {
        throw DataError("cannot read image payload");
    }
    return result;
}

void write_image(const std::filesystem::path& path,
                 const std::vector<std::uint8_t>& image) {
    std::ofstream file(path, std::ios::binary);
    file.write(reinterpret_cast<const char*>(image.data()),
               static_cast<std::streamsize>(image.size()));
    file.close();
    if (!file) {
        throw DataError("cannot write " + path.string());
    }
}

struct Row {
    Node from;
    Node to;
    CalibrationSample sample;
    unsigned partition{};
    unsigned distance{};
    bool bypass{};
    bool boundary{};
    bool block_near{};
    bool block_bbox{};
    unsigned region{};
};

struct Metrics {
    std::vector<double> errors;
    double score{};
    double absolute_relative{};
    double bias{};
    void add(TotalDelay prediction, TotalDelay truth) {
        const auto error = static_cast<double>(prediction) - truth;
        const auto relative =
            truth ? std::abs(error) / truth : (prediction == 0 ? 0.0 : 1.0);
        errors.push_back(relative);
        score +=
            truth ? 1 - std::tanh(4 * relative) : (prediction == 0 ? 1.0 : 0.0);
        absolute_relative += relative;
        bias += error;
    }
    double mean_score() const {
        return errors.empty() ? 0 : 100 * score / double(errors.size());
    }
    double mape() const {
        return errors.empty() ? 0 : absolute_relative / double(errors.size());
    }
    double p99() {
        if (errors.empty()) return 0;
        std::sort(errors.begin(), errors.end());
        return errors[static_cast<std::size_t>(double(errors.size() - 1) *
                                               .99)];
    }
    void write(std::ostream& out, const std::string& prefix) {
        if (errors.empty()) {
            return;
        }
        std::sort(errors.begin(), errors.end());
        const auto quantile = [&](double q) {
            return errors[static_cast<std::size_t>(double(errors.size() - 1) *
                                                   q)] *
                   100;
        };
        out << prefix << ',' << errors.size() << ',' << mean_score() << ','
            << 100 * absolute_relative / double(errors.size()) << ','
            << quantile(.95) << ',' << quantile(.99) << ','
            << bias / double(errors.size()) << '\n';
    }
};

Metrics evaluate(const std::vector<Row>& rows, const CalibrationTables& tables,
                 unsigned lower, unsigned upper, unsigned distance_lower = 0,
                 unsigned distance_upper = 1000) {
    Metrics result;
    for (const auto& row : rows) {
        if (row.partition >= lower && row.partition < upper &&
            row.distance >= distance_lower && row.distance < distance_upper) {
            result.add(row.bypass ? row.sample.base
                                  : calibrated_delay(row.sample.base,
                                                     calibration_correction(
                                                         tables, row.sample)),
                       row.sample.expected);
        }
    }
    return result;
}

void report_groups(std::ostream& out, const std::vector<Row>& rows,
                   const CalibrationTables& tables, const std::string& model,
                   unsigned lower, unsigned upper) {
    std::array<Metrics, 13> metrics;
    const std::array<std::string, 13> names{
        "all",           "distance=0",      "distance=1-7",
        "distance=8-31", "distance=32-127", "distance=128+",
        "boundary12",    "block-near12",    "block-bbox",
        "spatial-sw",    "spatial-se",      "spatial-nw",
        "spatial-ne"};
    for (const auto& row : rows) {
        if (row.partition < lower || row.partition >= upper) {
            continue;
        }
        const auto predicted =
            row.bypass
                ? row.sample.base
                : calibrated_delay(row.sample.base,
                                   calibration_correction(tables, row.sample));
        const auto truth = row.sample.expected;
        metrics[0].add(predicted, truth);
        const auto d = row.distance;
        metrics[d == 0    ? 1
                : d < 8   ? 2
                : d < 32  ? 3
                : d < 128 ? 4
                          : 5]
            .add(predicted, truth);
        if (row.boundary) metrics[6].add(predicted, truth);
        if (row.block_near) metrics[7].add(predicted, truth);
        if (row.block_bbox) metrics[8].add(predicted, truth);
        metrics[9 + row.region].add(predicted, truth);
    }
    for (std::size_t i = 0; i < metrics.size(); ++i) {
        metrics[i].write(out, model + ',' + names[i]);
    }
}

double cpu_seconds() {
    return static_cast<double>(std::clock()) / CLOCKS_PER_SEC;
}

void benchmark(std::ostream& out, const Architecture& architecture,
               const std::vector<Row>& rows,
               const std::vector<std::uint8_t>& old_image,
               const std::vector<std::uint8_t>& new_image) {
    std::uint64_t checksum = 0;
    out << "round,model,lookahead_startup_cpu_s,query_cpu_ns,checksum\n";
    for (unsigned round = 0; round < 5; ++round) {
        for (unsigned turn = 0; turn < 2; ++turn) {
            const bool old = ((round + turn) % 2) == 0;
            const auto& image = old ? old_image : new_image;
            const auto start = cpu_seconds();
            MapLookahead model(image, architecture);
            const auto startup = cpu_seconds() - start;
            for (const auto& row : rows) {
                checksum +=
                    model.estimate_delay(architecture, row.from, row.to);
            }
            const auto begin = cpu_seconds();
            constexpr unsigned kRepeats = 5;
            for (unsigned repeat = 0; repeat < kRepeats; ++repeat) {
                for (const auto& row : rows) {
                    checksum +=
                        model.estimate_delay(architecture, row.from, row.to);
                }
            }
            const auto elapsed = cpu_seconds() - begin;
            out << round << ',' << (old ? "legacy" : "hierarchical") << ','
                << startup << ','
                << elapsed * 1e9 / (double(rows.size()) * kRepeats) << ','
                << checksum << '\n';
        }
    }
}

int run(int argc, char** argv) {
    if (argc != 5) {
        throw DataError(
            "usage: vtr_exact_calibration_eval <architecture.bin> "
            "<lookahead.bin> <answers.csv> <output-directory>");
    }
    const std::filesystem::path directory = argv[4];
    std::filesystem::create_directories(directory);
    const auto arch_image = read_image(argv[1]);
    const auto architecture =
        Architecture::load(arch_image, {.build_reverse_graph = false});
    auto image = read_image(argv[2]);
    { const MapLookahead validate(image, architecture); }
    auto zero = fit_legacy_calibration({}, architecture.port_count());
    std::fill(zero.distance.begin(), zero.distance.end(), 0);
    replace_calibration(image, zero);
    zero = {};
    auto base = std::make_unique<MapLookahead>(image, architecture);
    const auto classes = calibration_classes(architecture);

    constexpr int kWidth = Architecture::kGridWidth;
    constexpr int kHeight = Architecture::kGridHeight;
    std::vector<int> prefix((kWidth + 1) * (kHeight + 1), 0);
    std::vector<bool> occupied(kWidth * kHeight, false);
    for (const auto& inst : architecture.instances()) {
        occupied[static_cast<std::size_t>(inst.y * kWidth + inst.x)] = true;
    }
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const auto p =
                static_cast<std::size_t>((y + 1) * (kWidth + 1) + x + 1);
            prefix[p] = !occupied[static_cast<std::size_t>(y * kWidth + x)] +
                        prefix[p - 1] + prefix[p - kWidth - 1] -
                        prefix[p - kWidth - 2];
        }
    }
    const auto missing = [&](int left, int bottom, int right, int top) {
        left = std::max(left, 0);
        bottom = std::max(bottom, 0);
        right = std::min(right + 1, kWidth);
        top = std::min(top + 1, kHeight);
        return prefix[static_cast<std::size_t>(top * (kWidth + 1) + right)] -
                   prefix[static_cast<std::size_t>(top * (kWidth + 1) + left)] -
                   prefix[static_cast<std::size_t>(bottom * (kWidth + 1) +
                                                   right)] +
                   prefix[static_cast<std::size_t>(bottom * (kWidth + 1) +
                                                   left)] !=
               0;
    };
    std::vector<Row> rows;
    std::vector<CalibrationSample> training;
    QueryCsvReader reader(std::filesystem::path(argv[3]), architecture);
    if (reader.kind() != CsvKind::kAnswer) {
        throw DataError("evaluation requires From,To,delay");
    }
    QueryRecord record;
    std::array<std::size_t, 3> counts{};
    while (reader.next(record)) {
        const auto from = record.from;
        const auto to = record.to;
        const int x = architecture.x_of(from.inst),
                  y = architecture.y_of(from.inst);
        const int tx = architecture.x_of(to.inst),
                  ty = architecture.y_of(to.inst);
        Row row;
        row.from = from;
        row.to = to;
        row.sample = calibration_sample(
            architecture, classes, from, to,
            base->estimate_base(architecture, from, to), *record.expected_delay,
            base->location_codes(), base->block_flags());
        row.bypass = from == to || (from.inst == to.inst &&
                                    base->local_cost(from.port, to.port) !=
                                        kMissingLookahead);
        row.partition = calibration_partition(architecture, from, to);
        row.distance =
            static_cast<unsigned>(std::max(std::abs(tx - x), std::abs(ty - y)));
        row.boundary = std::min({x, y, tx, ty, kWidth - 1 - x, kWidth - 1 - tx,
                                 kHeight - 1 - y, kHeight - 1 - ty}) < 12;
        row.block_near = missing(x - 12, y - 12, x + 12, y + 12) ||
                         missing(tx - 12, ty - 12, tx + 12, ty + 12);
        row.block_bbox = missing(std::min(x, tx), std::min(y, ty),
                                 std::max(x, tx), std::max(y, ty));
        row.region = static_cast<unsigned>(x < kWidth / 2) +
                     2U * static_cast<unsigned>(y < kHeight / 2);
        if (row.partition < 70 && !row.bypass) training.push_back(row.sample);
        ++counts[row.partition < 70 ? 0 : row.partition < 85 ? 1 : 2];
        rows.push_back(row);
    }
    if (counts[0] == 0 || counts[1] == 0 || counts[2] == 0) {
        throw DataError(
            "evaluation needs nonempty train, validation and test sets");
    }
    base.reset();
    std::cerr << "split=" << counts[0] << '/' << counts[1] << '/' << counts[2]
              << " classes=" << classes.count << '\n';
    auto legacy = fit_legacy_calibration(training, architecture.port_count());
    std::ofstream tuning(directory / "validation.csv");
    tuning << std::setprecision(12)
           << "model,pair_lambda,cell_lambda,count,accuracy_score,mape_pct,p95_"
              "pct,p99_pct,bias_ps\n";
    auto legacy_metrics = evaluate(rows, legacy, 70, 85);
    legacy_metrics.write(tuning, "legacy,0,0");
    double best_score = -1;
    CalibrationOptions selected;
    CalibrationTables best;
    std::ofstream validation_groups(directory / "validation_groups.csv");
    validation_groups << "model,group,count,accuracy_score,mape_pct,p95_pct,"
                         "p99_pct,bias_ps\n";
    report_groups(validation_groups, rows, legacy, "legacy", 70, 85);
    CalibrationOptions current_options;
    current_options.extra_features = 0;
    auto current = fit_calibration(training, classes, current_options);
    auto current_metrics = evaluate(rows, current, 70, 85);
    current_metrics.write(tuning, "current,4,4");
    report_groups(validation_groups, rows, current, "current", 70, 85);
    const double current_p99 = current_metrics.p99();
    const auto current_short = evaluate(rows, current, 70, 85, 1, 8).mape();
    const auto current_medium = evaluate(rows, current, 70, 85, 8, 32).mape();
    for (const double weight : {0.0, 1.0}) {
        for (const auto pair_lambda : {4, 16, 64}) {
            for (const auto cell_lambda : {4, 16, 64}) {
                const auto kind = weight == 0
                                      ? CalibrationStatistic::kMean
                                      : CalibrationStatistic::kRelativeMedian;
                CalibrationOptions options{
                    kind, double(pair_lambda), double(cell_lambda), 0, true, 0};
                const auto unfused =
                    fit_calibration(training, classes, options);
                for (const double retention : {0.0, .25, .5, .75}) {
                    auto fitted = unfused;
                    options.legacy_weight = retention;
                    for (std::size_t i = 0; i < fitted.distance.size(); ++i) {
                        fitted.distance[i] = quantize_calibration(
                            (1 - retention) * unfused.distance[i] +
                            retention * calibration_value(legacy, i));
                    }
                    auto metrics = evaluate(rows, fitted, 70, 85);
                    std::string name = weight == 0 ? "mean" : "relative-median";
                    name += "-legacy-" + std::to_string(retention);
                    metrics.write(
                        tuning, name + ',' + std::to_string(pair_lambda) + ',' +
                                    std::to_string(cell_lambda));
                    report_groups(validation_groups, rows, fitted,
                                  name + "-" + std::to_string(pair_lambda) +
                                      "-" + std::to_string(cell_lambda),
                                  70, 85);
                    tuning.flush();
                    validation_groups.flush();
                    const auto short_mape =
                        evaluate(rows, fitted, 70, 85, 1, 8).mape();
                    const auto medium_mape =
                        evaluate(rows, fitted, 70, 85, 8, 32).mape();
                    const bool eligible =
                        metrics.mean_score() > current_metrics.mean_score() &&
                        metrics.p99() <= current_p99 &&
                        short_mape < current_short &&
                        medium_mape < current_medium;
                    std::cerr << name << ' ' << pair_lambda << ' '
                              << cell_lambda
                              << " validation_score=" << metrics.mean_score()
                              << " eligible=" << eligible << '\n';
                    // Strict comparison: ties prefer the first candidate in the
                    // documented, deterministic enumeration.
                    if (eligible && metrics.mean_score() > best_score) {
                        best_score = metrics.mean_score();
                        selected = options;
                        best = std::move(fitted);
                    }
                }
            }
        }
    }
    if (best_score < 0) {
        selected = current_options;
        best = current;
        best_score = current_metrics.mean_score();
    }
    const std::array<unsigned, 4> extra_masks{
        kExtraCalibrationLocation, kExtraCalibrationObstacle,
        kExtraCalibrationShape, kExtraCalibrationAll};
    const std::array<const char*, 4> extra_names{"location", "obstacle",
                                                 "shape", "all-extras"};
    CalibrationTables extra_best = best;
    unsigned extra_selected = 0;
    double extra_score = best_score;
    const double extra_p99_limit = evaluate(rows, best, 70, 85).p99();
    for (std::size_t i = 0; i < extra_masks.size(); ++i) {
        auto trial = best;
        fit_extra_calibration(training, trial, extra_masks[i],
                              selected.cell_lambda);
        auto metrics = evaluate(rows, trial, 70, 85);
        metrics.write(tuning, std::string(extra_names[i]) + ",4,4");
        report_groups(validation_groups, rows, trial, extra_names[i], 70, 85);
        const bool eligible = metrics.mean_score() > extra_score &&
                              metrics.p99() <= extra_p99_limit;
        std::cerr << extra_names[i]
                  << " validation_score=" << metrics.mean_score()
                  << " eligible=" << eligible << '\n';
        if (eligible) {
            extra_score = metrics.mean_score();
            extra_selected = extra_masks[i];
            extra_best = std::move(trial);
        }
    }
    std::ofstream spatial(directory / "spatial_holdout.csv");
    spatial << "model,count,accuracy_score,mape_pct,p95_pct,p99_pct,bias_ps\n";
    std::vector<CalibrationSample> spatial_training;
    for (const auto& row : rows) {
        if (row.partition < 70 && !row.bypass &&
            architecture.x_of(row.from.inst) >= Architecture::kGridWidth / 2) {
            spatial_training.push_back(row.sample);
        }
    }
    auto spatial_fit = fit_calibration(spatial_training, classes, selected);
    auto spatial_metrics = evaluate(rows, spatial_fit, 70, 85);
    spatial_metrics.write(spatial, "hash-val-all");
    Metrics left;
    for (const auto& row : rows) {
        if (row.partition >= 70 && row.partition < 85 &&
            architecture.x_of(row.from.inst) < Architecture::kGridWidth / 2) {
            left.add(row.bypass
                         ? row.sample.base
                         : calibrated_delay(
                               row.sample.base,
                               calibration_correction(spatial_fit, row.sample)),
                     row.sample.expected);
        }
    }
    left.write(spatial, "spatial-left-x");
    spatial.close();
    best = std::move(extra_best);
    selected.extra_features = extra_selected;
    validation_groups.close();
    tuning.close();
    std::ofstream selection(directory / "selected.txt");
    selection << "statistic="
              << (selected.statistic == CalibrationStatistic::kMean
                      ? "mean"
                      : "relative-median")
              << "\npair_lambda=" << selected.pair_lambda
              << "\ncell_lambda=" << selected.cell_lambda
              << "\nlegacy_weight=" << selected.legacy_weight
              << "\nrefine_legacy=" << selected.refine_legacy
              << "\nextra_features=" << selected.extra_features
              << "\nvalidation_p99_relative_margin=0.01\n";
    selection.close();
    std::ofstream metrics(directory / "test.csv");
    metrics << std::setprecision(12)
            << "model,group,count,accuracy_score,mape_pct,p95_pct,p99_pct,bias_"
               "ps\n";
    // This run consults the test set only after freezing parameters. Reports
    // must disclose any prior experimental runs on the same holdout.
    report_groups(metrics, rows, legacy, "legacy", 85, 100);
    report_groups(metrics, rows, current, "current", 85, 100);
    report_groups(metrics, rows, best, "selected", 85, 100);
    metrics.close();
    auto old_test = evaluate(rows, current, 85, 100);
    auto new_test = evaluate(rows, best, 85, 100);
    const bool accepted = new_test.mean_score() >= old_test.mean_score() &&
                          new_test.p99() <= old_test.p99();
    auto old_image = image;
    replace_calibration(old_image, legacy);
    replace_calibration(image, best);
    write_image(directory / "legacy.bin", old_image);
    write_image(directory / "hierarchical.bin", image);
    legacy = {};
    best = {};
    {
        const MapLookahead runtime(image, architecture);
        // Check integer folding against the actual production lookup for every
        // row, not just a floating-point evaluation of the training model.
        auto tables = fit_calibration(training, classes, selected);
        std::ofstream requests(directory / "test_requests.csv");
        std::ofstream expected(directory / "test_expected.csv");
        requests << "From,To\n";
        expected << "From,To,delay\n";
        for (const auto& row : rows) {
            const auto prediction =
                row.bypass ? row.sample.base
                           : calibrated_delay(
                                 row.sample.base,
                                 calibration_correction(tables, row.sample));
            if (runtime.estimate_delay(architecture, row.from, row.to) !=
                prediction) {
                throw DataError(
                    "folded calibration differs from runtime prediction");
            }
            if (row.partition >= 85) {
                const auto pins = architecture.format_pin(row.from) + ',' +
                                  architecture.format_pin(row.to);
                requests << pins << '\n';
                expected << pins << ',' << prediction << '\n';
            }
        }
        requests.close();
        expected.close();
        if (!requests || !expected) {
            throw DataError(
                "cannot write test requests or expected predictions");
        }
    }
    std::ofstream timings(directory / "query_timing.csv");
    timings << std::setprecision(12);
    benchmark(timings, architecture, rows, old_image, image);
    timings.close();
    if (!tuning || !validation_groups || !metrics || !selection || !timings) {
        throw DataError("cannot write evaluation report");
    }
    if (!accepted) {
        throw DataError(
            "selected candidate failed final test accuracy/tail gates");
    }
    return 0;
}
}  // namespace

int main(int argc, char** argv) {
    try {
        return run(argc, argv);
    } catch (const std::exception& e) {
        std::cerr << "calibration evaluation: " << e.what() << '\n';
        return 1;
    }
}
