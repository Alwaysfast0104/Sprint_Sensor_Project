#include "MovingAverageFilter.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace {
std::size_t checkedSize(int windowSize) {
    if (windowSize <= 0) {
        throw std::invalid_argument("Window size must be positive");
    }
    return static_cast<std::size_t>(windowSize);
}

void validateReading(std::optional<double> reading) {
    if (reading && !std::isfinite(*reading)) {
        throw std::invalid_argument("A received reading must be finite");
    }
}
} // namespace

NaiveMovingAverageFilter::NaiveMovingAverageFilter(int windowSize)
    : windowSize_(checkedSize(windowSize)) {}

std::optional<double> NaiveMovingAverageFilter::update(std::optional<double> reading) {
    validateReading(reading);
    window_.push_back(reading);
    if (window_.size() > windowSize_) {
        window_.pop_front();
    }

    double sum = 0.0;
    std::size_t count = 0;
    for (const auto& value : window_) {
        if (value) {
            sum += *value;
            ++count;
        }
    }
    if (count == 0) {
        return std::nullopt;
    }
    return sum / static_cast<double>(count);
}

void NaiveMovingAverageFilter::reset() {
    window_.clear();
}

MovingAverageFilter::MovingAverageFilter(int windowSize)
    : buffer_(checkedSize(windowSize)) {}

std::optional<double> MovingAverageFilter::update(std::optional<double> reading) {
    validateReading(reading);
    auto& oldest = buffer_[next_];
    if (oldest) {
        sum_ -= *oldest;
        --validCount_;
        if (validCount_ == 0) {
            sum_ = 0.0;  // Discard rounding residue when the last reading expires.
        }
    }

    oldest = reading;
    next_ = (next_ + 1) % buffer_.size();
    if (reading) {
        sum_ += *reading;
        ++validCount_;
    }
    if (validCount_ == 0) {
        return std::nullopt;
    }
    return sum_ / static_cast<double>(validCount_);
}

void MovingAverageFilter::reset() {
    std::fill(buffer_.begin(), buffer_.end(), std::nullopt);
    next_ = 0;
    validCount_ = 0;
    sum_ = 0.0;
}

double MovingAverageFilter::groupDelaySeconds(double samplingRate) const {
    if (!std::isfinite(samplingRate) || samplingRate <= 0.0) {
        throw std::invalid_argument("Sampling rate must be finite and positive");
    }
    return 0.5 * static_cast<double>(buffer_.size() - 1) / samplingRate;
}
