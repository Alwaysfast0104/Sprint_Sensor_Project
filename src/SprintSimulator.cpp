#include "SprintSimulator.hpp"

#include <cmath>
#include <stdexcept>

SprintSimulator::SprintSimulator(double strideFrequency, double maxHeight,
                                 double samplingRate, double contactTime)
    : maxHeight_(maxHeight), samplingRate_(samplingRate), contactTime_(contactTime) {
    if (!std::isfinite(strideFrequency) || strideFrequency <= 0.0) {
        throw std::invalid_argument("Stride frequency must be finite and positive");
    }
    stridePeriod_ = 1.0 / strideFrequency;
    if (!std::isfinite(stridePeriod_) || !std::isfinite(contactTime) ||
        contactTime < 0.0 || contactTime >= stridePeriod_) {
        throw std::invalid_argument("Contact time must be in [0, stride period)");
    }
    if (!std::isfinite(maxHeight) || maxHeight < 0.0) {
        throw std::invalid_argument("Maximum height must be finite and non-negative");
    }
    if (!std::isfinite(samplingRate) || samplingRate <= 0.0) {
        throw std::invalid_argument("Sampling rate must be finite and positive");
    }
}

double SprintSimulator::trueDistance(double time) const {
    if (!std::isfinite(time) || time < 0.0) {
        throw std::invalid_argument("Time must be finite and non-negative");
    }

    const double phase = std::fmod(time, stridePeriod_);
    if (phase <= contactTime_) {
        return 0.0;
    }

    // Map the swing portion of this stride to [0, 1], with the peak at 0.5.
    constexpr double pi = 3.14159265358979323846;
    const double swingFraction = (phase - contactTime_) / (stridePeriod_ - contactTime_);
    const double wave = std::sin(pi * swingFraction);
    return maxHeight_ * wave * wave;
}

std::vector<double> SprintSimulator::generateSignal(double duration) const {
    if (!std::isfinite(duration) || duration < 0.0) {
        throw std::invalid_argument("Duration must be finite and non-negative");
    }

    std::vector<double> signal;
    const double count = std::ceil(duration * samplingRate_);
    if (count >= static_cast<double>(signal.max_size())) {
        throw std::length_error("Signal is too long");
    }
    signal.reserve(static_cast<std::size_t>(count));
    // Compute each timestamp from its index to avoid accumulating rounding error.
    for (std::size_t i = 0; ; ++i) {
        const double time = static_cast<double>(i) / samplingRate_;
        if (time >= duration) {
            break;
        }
        signal.push_back(trueDistance(time));
    }
    return signal;
}
