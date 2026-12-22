#include "SensorModel.hpp"
#include "SprintSimulator.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool condition, const char* message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

template <typename Function>
void expectInvalid(Function run) {
    try {
        run();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("Expected invalid_argument");
}

void testResponse() {
    SensorConfig config;
    config.noiseStdDev = 0.0;
    SensorModel ideal(config);
    const auto truth = SprintSimulator(2.0, 0.40, 100.0, 0.10).generateSignal(1.0);
    check(ideal.measureSignal({}).empty(), "Empty input");
    const auto readings = ideal.measureSignal(truth);
    check(readings.size() == truth.size(), "Preserve sample count");
    for (std::size_t i = 0; i < truth.size(); ++i) {
        check(readings[i].rawDistance == truth[i] && !readings[i].isOutlier,
              "An ideal sensor must reproduce the trajectory, including contact");
    }

    config.quadratic = 0.1;
    config.gain = 1.05;
    config.offset = 0.002;
    SensorModel biased(config);
    check(biased.measure(0.0).rawDistance == 0.002, "Zero-distance offset");
    check(std::abs(biased.measure(0.4).rawDistance.value() - 0.438) < 1e-12,
          "Quadratic response with non-unit gain");
}

void testFaults() {
    SensorConfig config;
    config.noiseStdDev = 0.0;
    config.outlierProbability = 1.0;
    config.outlierMagnitude = 0.07;
    SensorModel spikes(config);
    bool positive = false;
    bool negative = false;
    for (int i = 0; i < 100; ++i) {
        const auto reading = spikes.measure(0.0);
        const double raw = reading.rawDistance.value();
        check(reading.isOutlier && std::abs(raw) == 0.07, "Signed spike magnitude");
        positive |= raw > 0.0;
        negative |= raw < 0.0;
    }
    check(positive && negative, "Preserve both spike directions without clipping");

    config.missingProbability = 1.0;
    SensorModel lost(config);
    const auto readings = lost.measureSignal({0.0, 0.2, 0.4});
    check(readings.size() == 3, "Preserve timestamps on dropout");
    for (const auto& reading : readings) {
        check(!reading.rawDistance && !reading.isOutlier, "No spike label on missing data");
    }
}

void testReplayAndAlignment() {
    SensorConfig config;
    config.missingProbability = 0.25;
    config.outlierProbability = 0.25;
    const auto truth = SprintSimulator(2.0, 0.40, 100.0, 0.10).generateSignal(2.0);
    SensorModel batch(config);
    SensorModel stream(config);
    const auto readings = batch.measureSignal(truth);
    config.missingProbability = 0.0;
    SensorModel complete(config);
    int missing = 0;
    int spikes = 0;
    for (std::size_t i = 0; i < truth.size(); ++i) {
        const auto one = stream.measure(truth[i]);
        const auto full = complete.measure(truth[i]);
        check(one.rawDistance == readings.at(i).rawDistance &&
              one.isOutlier == readings[i].isOutlier, "Batch and stream must replay identically");
        if (!one.rawDistance) {
            ++missing;
        } else {
            check(one.rawDistance == full.rawDistance && one.isOutlier == full.isOutlier,
                  "Dropouts must not shift later noise or spikes");
            if (one.isOutlier) {
                ++spikes;
            }
        }
    }
    check(missing > 0 && spikes > 0, "Mixed faults exercised");
    SensorModel first(config);
    ++config.seed;
    SensorModel second(config);
    check(first.measure(0.2).rawDistance != second.measure(0.2).rawDistance,
          "Changing the seed changes the noise");
}

void testNoiseStatistics() {
    SensorConfig config;
    config.noiseStdDev = 0.008;
    SensorModel sensor(config);
    constexpr int count = 50000;
    double sum = 0.0;
    double sumSquares = 0.0;
    for (int i = 0; i < count; ++i) {
        const double error = sensor.measure(0.2).rawDistance.value() - 0.2;
        sum += error;
        sumSquares += error * error;
    }
    const double mean = sum / count;
    const double stdDev = std::sqrt(sumSquares / count - mean * mean);
    check(std::abs(mean) < 0.00025, "Noise mean near zero");
    check(std::abs(stdDev - config.noiseStdDev) < 0.00025, "Configured noise scale");
}

void testInvalidInputs() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    SensorModel sensor;
    for (double distance : {-0.01, nan, inf}) {
        expectInvalid([&] { sensor.measure(distance); });
    }
    for (double p : {-0.01, 1.01, nan, inf}) {
        SensorConfig config;
        config.missingProbability = p;
        expectInvalid([&] { SensorModel invalid(config); });
        config.missingProbability = 0.0;
        config.outlierProbability = p;
        expectInvalid([&] { SensorModel invalid(config); });
    }
    SensorConfig config;
    config.noiseStdDev = -0.01;
    expectInvalid([&] { SensorModel invalid(config); });
    config.noiseStdDev = 0.0;
    config.outlierMagnitude = inf;
    expectInvalid([&] { SensorModel invalid(config); });
    config.outlierMagnitude = 0.05;
    config.quadratic = nan;
    expectInvalid([&] { SensorModel invalid(config); });
}
} // namespace

int main() {
    try {
        testResponse();
        testFaults();
        testReplayAndAlignment();
        testNoiseStatistics();
        testInvalidInputs();
        std::cout << "Sensor response, faults, replay, noise and validation passed.\n";
    } catch (const std::exception& error) {
        std::cerr << "Sensor test failed: " << error.what() << '\n';
        return 1;
    }
}
