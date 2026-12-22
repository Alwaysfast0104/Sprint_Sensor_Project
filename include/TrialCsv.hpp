#pragma once

#include "PiecewiseLinearCalibrator.hpp"
#include "SensorModel.hpp"

#include <filesystem>
#include <optional>
#include <vector>

// One row per sampling instant, even when the sensor receives no echo.
struct TrialSample {
    double time;   // Seconds
    double truth;  // Metres, like all readings below
    SensorReading sensor;
    std::optional<double> filtered;
    CalibratedReading calibrated;
    CalibratedReading combined;
};

struct TrialData {
    std::vector<CalibrationPoint> points;
    std::vector<TrialSample> samples;
};

// The calibration curve and the time series belong to the same trial.
TrialData readTrialCsv(const std::filesystem::path& directory);
void writeTrialCsv(const std::filesystem::path& directory, const TrialData& trial,
                   bool overwrite = false);
