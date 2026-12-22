#include "TrialCsv.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;

namespace {
void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template <typename Function>
void expectFailure(Function run, const std::string& message) {
    try {
        run();
    } catch (const std::exception& error) {
        if (std::string(error.what()).find(message) == std::string::npos) {
            throw;
        }
        return;
    }
    throw std::runtime_error("Expected error containing " + message);
}

std::string contents(const fs::path& path) {
    std::ifstream file(path);
    check(file.is_open(), "Cannot read test output");
    return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

void testCsv(const fs::path& directory) {
    const auto points = directory / "calibration.csv";
    const auto samples = directory / "simulated_sensor_data.csv";
    const CalibratedReading missing{std::nullopt, false};
    const TrialData trial{
        {{0.0, 0.0}, {0.5, 0.25}},
        {
            {0.00, 0.0, {std::nullopt, false}, std::nullopt, missing, missing},
            {0.01, 0.0, {0.0, false}, 0.0, {0.0, false}, {0.0, false}},
            {0.02, 0.0, {-0.125, true}, -0.0625, {-0.0625, true}, {-0.03125, true}},
            {0.03, 0.0, {std::nullopt, false}, -0.125, missing, {-0.0625, true}},
            {0.04, 0.12345678901234568, {0.6, false}, 0.6, {0.3, true}, {0.3, true}}
        }
    };
    expectFailure([&] { readTrialCsv(directory); }, "Cannot open");

    // The second target alone must protect the pair before the first write.
    std::ofstream(samples) << "keep me";
    expectFailure([&] { writeTrialCsv(directory, trial); }, "--force");
    check(!fs::exists(points) && contents(samples) == "keep me", "Overwrite guard failed");
    writeTrialCsv(directory, trial, true);
    expectFailure([&] { writeTrialCsv(directory, trial); }, "--force");

    const auto csv = contents(samples);
    check(csv.find("0,0,,,,,missing,0,0\n") != std::string::npos, "Empty window must stay blank");
    check(csv.find("0.01,0,0,0,0,0,received,0,0\n") != std::string::npos, "Lost valid zero");
    check(contents(points) == "reference_m,measured_m\n0,0\n0.25,0.5\n", "Swapped calibration axes");
    const auto saved = readTrialCsv(directory);
    check(saved.points.size() == 2 && saved.points[1].measured == 0.5 &&
          saved.points[1].reference == 0.25, "Calibration round trip failed");
    check(saved.samples.size() == trial.samples.size(), "Lost timestamps");
    for (std::size_t i = 0; i < trial.samples.size(); ++i) {
        const auto& a = trial.samples[i];
        const auto& b = saved.samples[i];
        check(a.time == b.time && a.truth == b.truth &&
              a.sensor.rawDistance == b.sensor.rawDistance && a.sensor.isOutlier == b.sensor.isOutlier &&
              a.filtered == b.filtered && a.calibrated.distance == b.calibrated.distance &&
              a.calibrated.extrapolated == b.calibrated.extrapolated &&
              a.combined.distance == b.combined.distance &&
              a.combined.extrapolated == b.combined.extrapolated, "Sample round trip failed");
    }

    const auto header = csv.substr(0, csv.find('\n') + 1);
    auto reject = [&](const std::string& data, const std::string& reason) {
        std::ofstream(samples) << data;
        expectFailure([&] { readTrialCsv(directory); }, reason);
    };
    reject("bad header\n", ":1:");
    reject(header, "No data");
    reject(header + "0,0,\n", "columns");
    reject(header + "0,0,,,,,missing,0,0,\n", "columns");
    reject(header + "0,NaN,,,,,missing,0,0\n", "finite");
    reject(header + "0,0,3mm,0,0,0,received,0,0\n", "finite");
    reject(header + "0,0,,,,,outlier,0,0\n", "raw_status");
    reject(header + "0,0,,,,,missing,2,0\n", "flag");
    reject(header + "0,0,,,,,missing,1,0\n", "Correction");
    reject(csv + "0.04,0,,,,,missing,0,0\n", "strictly increasing");

    std::ofstream(samples, std::ios::binary) << "\xEF\xBB\xBF" << header.substr(0, header.size() - 1)
                                           << "\r\n0,0,,,,,missing,0,0\r\n";
    check(readTrialCsv(directory).samples.size() == 1, "UTF-8 BOM or CRLF failed");
    std::ofstream(samples) << csv;
    std::ofstream(points) << "reference_m,measured_m\n0,0\n0.5,0.5\n";
    expectFailure([&] { readTrialCsv(directory); }, "Correction");
    std::ofstream(points) << "reference_m,measured_m\n0,0\n0.5,0\n";
    expectFailure([&] { readTrialCsv(directory); }, "Duplicate");
}
} // namespace

int main() try {
    const fs::path directory = "trial_csv_test";
    check(fs::create_directory(directory), "Test directory already exists");
    testCsv(directory);
    fs::remove(directory / "calibration.csv");
    fs::remove(directory / "simulated_sensor_data.csv");
    fs::remove(directory);
    std::cout << "CSV round trip, validation and overwrite protection passed.\n";
} catch (const std::exception& error) {
    std::cerr << "CSV test failed: " << error.what() << '\n';
    return 1;
}
