#include "MovingAverageFilter.hpp"
#include "SensorModel.hpp"
#include "SprintSimulator.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <optional>
#include <vector>

namespace {
void printValue(std::optional<double> value, double scale = 1.0) {
    std::cout << std::setw(13);
    if (value) {
        std::cout << *value * scale;
    } else {
        std::cout << "--";
    }
}

void compareWindows(const std::vector<double>& signal,
                    const std::vector<SensorReading>& readings,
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
              << "   N   Delay (ms)   Clean (mm)  Sensor (mm)     Lag (ms)\n";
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
        printValue(lagMs);
        std::cout << '\n';
    }
    std::cout << "Delay is theoretical. Clean and Sensor are filtered peak heights.\n"
              << "Lag is the filtered sensor peak time minus the reference peak time.\n";
}
} // namespace

int main() {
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

    std::cout << "Synthetic heel clearance (" << signal.size() << " samples, seed "
              << config.seed << ", N=" << windowSize << ")\n"
              << "Time (s)    Truth (m)      Raw (m) Filtered (m)    Raw status\n"
              << std::fixed << std::setprecision(4);
    for (std::size_t i = 0; i < signal.size(); ++i) {
        const auto& reading = readings[i];
        std::cout << std::setw(8) << static_cast<double>(i) / samplingRate
                  << std::setw(13) << signal[i];
        printValue(reading.rawDistance);
        printValue(filter.update(reading.rawDistance));
        const char* status = !reading.rawDistance ? "missing" :
                             reading.isOutlier ? "outlier" : "received";
        std::cout << "    " << status << '\n';
    }
    compareWindows(signal, readings, samplingRate, strideFrequency);
}
