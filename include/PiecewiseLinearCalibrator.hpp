#pragma once

#include <optional>
#include <vector>

struct CalibrationPoint {
    double measured;   // Mean sensor reading (m)
    double reference;  // Known static distance (m)
};

struct CalibratedReading {
    std::optional<double> distance;  // Metres, empty when the input is missing
    bool extrapolated;
};

class PiecewiseLinearCalibrator {
public:
    // Points may arrive in any order. Both axes must increase together.
    explicit PiecewiseLinearCalibrator(std::vector<CalibrationPoint> points);

    // Outside the measured range, extend the nearest end segment.
    double correct(double measurement) const;
    CalibratedReading correctReading(std::optional<double> measurement) const;

private:
    std::vector<CalibrationPoint> points_;
};
