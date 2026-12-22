#include "MovingAverageFilter.hpp"
#include "PiecewiseLinearCalibrator.hpp"
#include "SensorModel.hpp"
#include "SprintSimulator.hpp"
#include "TrialCsv.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
constexpr int echoesPerPoint = 100;

std::vector<CalibrationPoint> collectStaticPoints(SensorModel& sensor) {
    constexpr int maxAttempts = 10 * echoesPerPoint;  // Bound retries if echoes stop.
    std::vector<CalibrationPoint> points;
    for (int cm = 0; cm <= 40; cm += 5) {
        const double reference = cm / 100.0;
        double sum = 0.0;
        int received = 0;
        for (int attempt = 0; attempt < maxAttempts && received < echoesPerPoint; ++attempt) {
            const auto raw = sensor.measure(reference).rawDistance;
            if (raw) {
                sum += *raw;
                ++received;
            }
        }
        if (received != echoesPerPoint) {
            throw std::runtime_error("Too few echoes for static calibration. Check missingProbability.");
        }
        points.push_back({sum / received, reference});
    }
    return points;
}

void printValue(std::optional<double> value, double scale = 1.0) {
    std::cout << std::setw(13);
    if (value) {
        std::cout << *value * scale;
    } else {
        std::cout << "--";
    }
}

void printCorrected(const CalibratedReading& reading, double scale = 1.0) {
    printValue(reading.distance, scale);
    std::cout << (reading.extrapolated ? '*' : ' ');
}

void printTrial(const TrialData& trial, const std::string& calibrationInfo,
                const std::string& sampleInfo) {
    std::cout << "Static calibration (" << calibrationInfo << ")\n"
              << "Reference (m)     Mean (m)\n" << std::fixed << std::setprecision(6);
    for (const auto& point : trial.points) {
        printValue(point.reference);
        printValue(point.measured);
        std::cout << '\n';
    }

    std::cout << "\nSynthetic heel clearance (" << trial.samples.size() << " samples, "
              << sampleInfo << ")\n"
              << "Calibrated = correct(raw). Combined = correct(filtered). * = extrapolated.\n"
              << "Time (s)    Truth (m)      Raw (m) Filtered (m)    Calib (m)  Combined (m)     Raw status\n"
              << std::setprecision(4);
    for (const auto& row : trial.samples) {
        std::cout << std::setw(8) << row.time << std::setw(13) << row.truth;
        printValue(row.sensor.rawDistance);
        printValue(row.filtered);
        printCorrected(row.calibrated);
        printCorrected(row.combined);
        const char* status = !row.sensor.rawDistance ? "missing" :
                             row.sensor.isOutlier ? "outlier" : "received";
        std::cout << "    " << status << '\n';
    }
}

void compareWindows(const std::vector<double>& signal,
                    const std::vector<SensorReading>& readings,
                    const PiecewiseLinearCalibrator& calibrator,
                    double samplingRate, double strideFrequency) {
    // Compare peaks within the same stride, even if a later stride is noisier.
    const double period = 1.0 / strideFrequency;
    std::size_t end = 0;
    while (end < signal.size() && static_cast<double>(end) / samplingRate < period) {
        ++end;
    }
    if (end == 0) {
        return;
    }
    const auto peak = std::max_element(signal.begin(), signal.begin() + end);
    const double peakIndex = static_cast<double>(peak - signal.begin());
    std::cout << "\nFirst stride (sampled reference peak " << std::setprecision(1)
              << *peak * 1000.0 << " mm at " << peakIndex * 1000.0 / samplingRate << " ms)\n"
              << "   N   Delay (ms)   Clean (mm)  Sensor (mm) Combined (mm)      Lag (ms)\n";
    for (int n : {1, 3, 5, 7, 9, 11, 15, 21}) {
        MovingAverageFilter clean(n);
        MovingAverageFilter sensorFilter(n);
        double cleanPeak = 0.0;
        std::optional<double> sensorPeak;
        std::optional<double> lagMs;
        for (std::size_t i = 0; i < end; ++i) {
            cleanPeak = std::max(cleanPeak, clean.update(signal[i]).value());
            const auto filtered = sensorFilter.update(readings[i].rawDistance);
            if (filtered && (!sensorPeak || *filtered > *sensorPeak)) {
                sensorPeak = *filtered;
                lagMs = (static_cast<double>(i) - peakIndex) * 1000.0 / samplingRate;
            }
        }
        std::cout << std::setw(4) << n;
        printValue(clean.groupDelaySeconds(samplingRate), 1000.0);
        printValue(cleanPeak, 1000.0);
        printValue(sensorPeak, 1000.0);
        // A strictly increasing correction preserves the location of the maximum.
        std::cout << ' ';
        printCorrected(calibrator.correctReading(sensorPeak), 1000.0);
        printValue(lagMs);
        std::cout << '\n';
    }
    std::cout << "Delay is theoretical. Clean and Sensor are filtered peak heights.\n"
              << "Combined corrects the filtered peak. Both share the same lag relative to truth.\n";
}
} // namespace

int main(int argc, char* argv[]) try {
    const std::string mode = argc > 1 ? argv[1] : "";
    if (argc == 2 && mode == "--replay") {
        const auto trial = readTrialCsv("data");
        printTrial(trial, "data/calibration.csv", "data/simulated_sensor_data.csv");
        return 0;
    }
    const bool overwrite = argc == 3 && std::string(argv[2]) == "--force";
    if (argc != 1 && !(mode == "--export" && (argc == 2 || overwrite))) {
        std::cerr << "Usage: sprint_demo [--export [--force] | --replay]\n";
        return 1;
    }

    constexpr double strideFrequency = 2.0;  // Same-foot strides per second
    constexpr double maxHeight = 0.40;       // m
    constexpr double samplingRate = 100.0;   // Hz
    constexpr double contactTime = 0.10;     // s
    constexpr double duration = 1.0;         // s
    constexpr int windowSize = 5;            // Sampling instants

    const SprintSimulator simulator(strideFrequency, maxHeight, samplingRate, contactTime);
    const auto signal = simulator.generateSignal(duration);

    SensorConfig config;
    config.quadratic = 0.10;           // 1/m
    config.gain = 1.0;
    config.offset = 0.002;             // m
    config.noiseStdDev = 0.005;        // m
    config.outlierProbability = 0.01;
    config.outlierMagnitude = 0.050;   // m
    config.missingProbability = 0.01;
    config.seed = 42;
    SensorModel sensor(config);
    const auto readings = sensor.measureSignal(signal);
    MovingAverageFilter filter(windowSize);

    SensorConfig staticConfig = config;
    staticConfig.seed = config.seed + 1;
    SensorModel staticSensor(staticConfig);
    TrialData trial;
    trial.points = collectStaticPoints(staticSensor);
    const PiecewiseLinearCalibrator calibrator(trial.points);
    trial.samples.reserve(signal.size());
    for (std::size_t i = 0; i < signal.size(); ++i) {
        const auto& reading = readings[i];
        const auto filtered = filter.update(reading.rawDistance);
        trial.samples.push_back({static_cast<double>(i) / samplingRate, signal[i], reading,
                                 filtered, calibrator.correctReading(reading.rawDistance),
                                 calibrator.correctReading(filtered)});
    }
    if (mode == "--export") {
        writeTrialCsv("data", trial, overwrite);
        std::cout << "Saved data/calibration.csv and data/simulated_sensor_data.csv\n";
    }
    printTrial(trial, std::to_string(echoesPerPoint) + " echoes per point, seed " +
               std::to_string(staticConfig.seed),
               "seed " + std::to_string(config.seed) + ", N=" + std::to_string(windowSize));
    compareWindows(signal, readings, calibrator, samplingRate, strideFrequency);
} catch (const std::exception& error) {
    std::cerr << "Demo failed: " << error.what() << '\n';
    return 1;
}
