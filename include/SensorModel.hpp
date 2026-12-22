#pragma once

#include <cstdint>
#include <optional>
#include <random>
#include <vector>

struct SensorConfig {
    // Response in metres: a*x^2 + b*x + c, with x in metres.
    double quadratic = 0.0;        // a (1/m)
    double gain = 1.0;             // b
    double offset = 0.0;           // c (m)
    double noiseStdDev = 0.005;    // m
    double outlierProbability = 0.0;  // Per received echo
    double outlierMagnitude = 0.05;   // m, either sign
    double missingProbability = 0.0;  // Per sampling instant
    std::uint32_t seed = 42;
};

struct SensorReading {
    std::optional<double> rawDistance;  // Metres, empty if there was no echo
    bool isOutlier;  // Simulation label for evaluation only
};

class SensorModel {
public:
    explicit SensorModel(SensorConfig config = {});

    // Calls advance one random stream. Construct a new model to replay it.
    SensorReading measure(double trueDistance);
    std::vector<SensorReading> measureSignal(const std::vector<double>& signal);

private:
    SensorConfig config_;
    std::mt19937 generator_;
    std::normal_distribution<double> standardNormal_{0.0, 1.0};
};
