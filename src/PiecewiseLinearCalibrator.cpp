#include "PiecewiseLinearCalibrator.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

PiecewiseLinearCalibrator::PiecewiseLinearCalibrator(std::vector<CalibrationPoint> points)
    : points_(std::move(points)) {
    if (points_.size() < 2) {
        throw std::invalid_argument("Calibration requires at least two points");
    }
    // Check before sorting because NaN would invalidate the comparison.
    for (const auto& point : points_) {
        if (!std::isfinite(point.measured) || !std::isfinite(point.reference) ||
            point.reference < 0.0) {
            throw std::invalid_argument("Calibration needs finite values and non-negative references");
        }
    }
    std::sort(points_.begin(), points_.end(), [](const auto& a, const auto& b) {
        return a.measured < b.measured;
    });
    for (std::size_t i = 1; i < points_.size(); ++i) {
        if (points_[i].measured == points_[i - 1].measured) {
            throw std::invalid_argument("Duplicate measured distance in calibration");
        }
        if (points_[i].reference <= points_[i - 1].reference) {
            throw std::invalid_argument("Reference distances must increase with measurements");
        }
    }
}

double PiecewiseLinearCalibrator::correct(double measurement) const {
    if (!std::isfinite(measurement)) {
        throw std::invalid_argument("Measurement must be finite");
    }
    auto right = std::lower_bound(points_.begin(), points_.end(), measurement,
                                  [](const CalibrationPoint& point, double value) {
                                      return point.measured < value;
                                  });
    if (right != points_.end() && right->measured == measurement) {
        return right->reference;
    }
    // Keep the input unchanged for extrapolation, moving only the segment.
    if (right == points_.begin()) {
        ++right;
    } else if (right == points_.end()) {
        --right;
    }
    const auto& left = *(right - 1);
    const double fraction = (measurement - left.measured) / (right->measured - left.measured);
    const double distance = left.reference + fraction * (right->reference - left.reference);
    if (!std::isfinite(distance)) {
        throw std::overflow_error("Corrected distance is outside the finite range");
    }
    return distance;
}

CalibratedReading PiecewiseLinearCalibrator::correctReading(std::optional<double> measurement) const {
    if (!measurement) {
        return {std::nullopt, false};
    }
    const bool outside = *measurement < points_.front().measured ||
                         *measurement > points_.back().measured;
    return {correct(*measurement), outside};
}
