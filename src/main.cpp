#include "SensorModel.hpp"
#include "SprintSimulator.hpp"

#include <iomanip>
#include <iostream>

int main() {
    constexpr double strideFrequency = 2.0;  // Same-foot strides per second
    constexpr double maxHeight = 0.40;       // m
    constexpr double samplingRate = 100.0;   // Hz
    constexpr double contactTime = 0.10;     // s
    constexpr double duration = 1.0;         // s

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

    std::cout << "Synthetic heel clearance (" << signal.size() << " samples, seed "
              << config.seed << ")\n"
              << "Time (s)    Truth (m)      Raw (m)    Status\n"
              << std::fixed << std::setprecision(4);
    for (std::size_t i = 0; i < signal.size(); ++i) {
        const auto& reading = readings[i];
        std::cout << std::setw(8) << static_cast<double>(i) / samplingRate
                  << std::setw(13) << signal[i] << std::setw(13);
        if (reading.rawDistance) {
            std::cout << *reading.rawDistance
                      << (reading.isOutlier ? "    outlier\n" : "    received\n");
        } else {
            std::cout << "--" << "    missing\n";
        }
    }
}
