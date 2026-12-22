#include "SensorModel.hpp"

#include <cmath>
#include <stdexcept>

namespace {
bool validProbability(double p) {
    return p >= 0.0 && p <= 1.0;
}
} // namespace

SensorModel::SensorModel(SensorConfig config)
    : config_(config), generator_(config.seed) {
    if (!std::isfinite(config.quadratic) || !std::isfinite(config.gain) ||
        !std::isfinite(config.offset)) {
        throw std::invalid_argument("Sensor response coefficients must be finite");
    }
    if (!std::isfinite(config.noiseStdDev) || config.noiseStdDev < 0.0 ||
        !std::isfinite(config.outlierMagnitude) || config.outlierMagnitude < 0.0) {
        throw std::invalid_argument("Noise and outlier scales must be finite and non-negative");
    }
    if (!validProbability(config.missingProbability) ||
        !validProbability(config.outlierProbability)) {
        throw std::invalid_argument("Sensor probabilities must be in [0, 1]");
    }
}

SensorReading SensorModel::measure(double trueDistance) {
    if (!std::isfinite(trueDistance) || trueDistance < 0.0) {
        throw std::invalid_argument("True distance must be finite and non-negative");
    }

    // Draw the same variables at every timestamp, even when an echo is lost.
    // Changing the dropout rate then leaves the noise at other times unchanged.
    const double noise = config_.noiseStdDev * standardNormal_(generator_);
    const bool missing = std::bernoulli_distribution(config_.missingProbability)(generator_);
    const bool outlier = std::bernoulli_distribution(config_.outlierProbability)(generator_);
    const double sign = std::bernoulli_distribution(0.5)(generator_) ? 1.0 : -1.0;
    if (missing) {
        return {std::nullopt, false};
    }

    const double response = (config_.quadratic * trueDistance + config_.gain)
                            * trueDistance + config_.offset;
    const double spike = outlier ? sign * config_.outlierMagnitude : 0.0;
    const double raw = response + noise + spike;
    if (!std::isfinite(raw)) {
        throw std::overflow_error("Sensor reading is outside the finite range");
    }
    return {raw, outlier};
}

std::vector<SensorReading> SensorModel::measureSignal(const std::vector<double>& signal) {
    std::vector<SensorReading> readings;
    readings.reserve(signal.size());
    for (double distance : signal) {
        readings.push_back(measure(distance));
    }
    return readings;
}
