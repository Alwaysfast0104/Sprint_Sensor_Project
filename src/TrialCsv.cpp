#include "TrialCsv.hpp"

#include <charconv>
#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;

namespace {
constexpr auto calibrationFile = "calibration.csv";
constexpr auto samplesFile = "simulated_sensor_data.csv";
constexpr auto calibrationHeader = "reference_m,measured_m";
constexpr auto samplesHeader =
    "time_s,truth_m,raw_m,filtered_m,calibrated_m,combined_m,"
    "raw_status,calibrated_extrapolated,combined_extrapolated";

using Fields = std::vector<std::string>;

// The two schemas contain only decimal numbers, fixed labels and empty cells.
Fields split(const std::string& line) {
    Fields fields;
    std::size_t start = 0;
    while (true) {
        const auto comma = line.find(',', start);
        fields.push_back(line.substr(start, comma - start));
        if (comma == std::string::npos) {
            return fields;
        }
        start = comma + 1;
    }
}

double number(const std::string& field) {
    double value;
    const char* end = field.data() + field.size();
    const auto result = std::from_chars(field.data(), end, value);
    if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(value)) {
        throw std::runtime_error("Expected a finite number, got '" + field + "'");
    }
    return value;
}

std::optional<double> reading(const std::string& field) {
    if (field.empty()) {
        return std::nullopt;
    }
    return number(field);
}

bool flag(const std::string& field) {
    if (field != "0" && field != "1") {
        throw std::runtime_error("Extrapolation flag must be 0 or 1");
    }
    return field == "1";
}

template <typename AddRow>
void readRows(const fs::path& path, const std::string& header, AddRow addRow) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("Cannot open " + path.string());
    }
    const auto columns = split(header).size();
    std::string line;
    std::size_t row = 0;
    while (std::getline(input, line)) {
        ++row;
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (row == 1) {
            if (line.compare(0, 3, "\xEF\xBB\xBF") == 0) {
                line.erase(0, 3);  // Optional UTF-8 byte order mark
            }
            if (line != header) {
                throw std::runtime_error(path.string() + ":1: Expected " + header);
            }
            continue;
        }
        try {
            const auto fields = split(line);
            if (fields.size() != columns) {
                throw std::runtime_error("Expected " + std::to_string(columns) + " columns");
            }
            addRow(fields);
        } catch (const std::runtime_error& error) {
            throw std::runtime_error(path.string() + ":" + std::to_string(row) + ": " + error.what());
        }
    }
    if (input.bad() || !input.eof()) {
        throw std::runtime_error("Read failed for " + path.string());
    }
    if (row < 2) {
        throw std::runtime_error("No data rows in " + path.string());
    }
}

void checkCorrection(const CalibratedReading& saved, const CalibratedReading& expected) {
    if (saved.extrapolated != expected.extrapolated ||
        saved.distance.has_value() != expected.distance.has_value() ||
        (saved.distance && (!std::isfinite(*saved.distance) ||
                            std::abs(*saved.distance - *expected.distance) > 1e-12))) {
        throw std::runtime_error("Correction or extrapolation flag disagrees with calibration table");
    }
}

void validate(const TrialData& trial) {
    const PiecewiseLinearCalibrator curve(trial.points);
    if (trial.samples.empty()) {
        throw std::runtime_error("A trial requires at least one sample");
    }
    double previous = -1.0;
    for (std::size_t i = 0; i < trial.samples.size(); ++i) {
        const auto& sample = trial.samples[i];
        const auto& raw = sample.sensor.rawDistance;
        try {
            if (!std::isfinite(sample.time) || sample.time < 0 || sample.time <= previous) {
                throw std::runtime_error("Times must be finite, non-negative and strictly increasing");
            }
            if (!std::isfinite(sample.truth) || sample.truth < 0) {
                throw std::runtime_error("Truth must be finite and non-negative");
            }
            if ((!raw && sample.sensor.isOutlier) || (raw && !sample.filtered)) {
                throw std::runtime_error("Inconsistent echo status or filtered reading");
            }
            checkCorrection(sample.calibrated, curve.correctReading(raw));
            checkCorrection(sample.combined, curve.correctReading(sample.filtered));
        } catch (const std::exception& error) {
            throw std::runtime_error(std::string(samplesFile) + ":" + std::to_string(i + 2) +
                                     ": " + error.what());
        }
        previous = sample.time;
    }
}

// Shortest decimal representation that converts back to the same double.
std::string cell(std::optional<double> value) {
    if (!value) {
        return {};
    }
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), *value);
    if (result.ec != std::errc{}) {
        throw std::runtime_error("Cannot format CSV number");
    }
    return std::string(buffer, result.ptr);
}

void writeFiles(const fs::path& directory, const TrialData& trial) {
    std::ofstream calibration(directory / calibrationFile);
    std::ofstream samples(directory / samplesFile);
    if (!calibration || !samples) {
        throw std::runtime_error("Cannot open CSV outputs in " + directory.string());
    }
    calibration << calibrationHeader << '\n';
    for (const auto& point : trial.points) {
        calibration << cell(point.reference) << ',' << cell(point.measured) << '\n';
    }
    samples << samplesHeader << '\n';
    for (const auto& row : trial.samples) {
        const char* status = !row.sensor.rawDistance ? "missing" :
                             row.sensor.isOutlier ? "outlier" : "received";
        samples << cell(row.time) << ',' << cell(row.truth) << ',' << cell(row.sensor.rawDistance)
                << ',' << cell(row.filtered) << ',' << cell(row.calibrated.distance) << ','
                << cell(row.combined.distance) << ',' << status << ','
                << row.calibrated.extrapolated << ',' << row.combined.extrapolated << '\n';
    }
    calibration.close();
    samples.close();
    if (!calibration || !samples) {
        throw std::runtime_error("CSV write failed in " + directory.string());
    }
}
} // namespace

TrialData readTrialCsv(const fs::path& directory) {
    TrialData trial;
    readRows(directory / calibrationFile, calibrationHeader, [&](const Fields& fields) {
        trial.points.push_back({number(fields[1]), number(fields[0])});
    });
    readRows(directory / samplesFile, samplesHeader, [&](const Fields& fields) {
        const auto raw = reading(fields[2]);
        const auto& status = fields[6];
        if (raw ? (status != "received" && status != "outlier") : status != "missing") {
            throw std::runtime_error("Invalid raw_status for this raw_m cell");
        }
        trial.samples.push_back({number(fields[0]), number(fields[1]), {raw, status == "outlier"},
                                 reading(fields[3]), {reading(fields[4]), flag(fields[7])},
                                 {reading(fields[5]), flag(fields[8])}});
    });
    validate(trial);
    return trial;
}

void writeTrialCsv(const fs::path& directory, const TrialData& trial, bool overwrite) {
    validate(trial);
    fs::create_directories(directory);
    // Finish both writes before replacing any existing output.
    const auto staging = directory / ".sprint-export";
    const auto calibration = directory / calibrationFile;
    const auto backup = staging / "previous.csv";
    if (!fs::create_directory(staging)) {
        throw std::runtime_error("Export directory already in use: " + staging.string());
    }
    bool installedCalibration = false;
    try {
        for (const auto name : {calibrationFile, samplesFile}) {
            const auto path = directory / name;
            const auto status = fs::symlink_status(path);
            if (fs::exists(status) && !overwrite) {
                throw std::runtime_error(path.string() +
                                         " already exists. Use --export --force to replace both files.");
            }
            if (fs::exists(status) && !fs::is_regular_file(status)) {
                throw std::runtime_error("Expected a regular file at " + path.string());
            }
        }
        writeFiles(staging, trial);
        if (fs::exists(calibration)) {
            fs::rename(calibration, backup);
        }
        fs::rename(staging / calibrationFile, calibration);
        installedCalibration = true;
        fs::rename(staging / samplesFile, directory / samplesFile);
    } catch (...) {
        // The second file may be locked by a spreadsheet application.
        if (fs::exists(backup)) {
            fs::rename(backup, calibration);
        } else if (installedCalibration) {
            fs::remove(calibration);
        }
        std::error_code ignored;
        fs::remove(staging / calibrationFile, ignored);
        fs::remove(staging / samplesFile, ignored);
        fs::remove(staging, ignored);
        throw;
    }
    fs::remove(backup);
    fs::remove(staging);
}
