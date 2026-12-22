#include "MovingAverageFilter.hpp"
#include "PiecewiseLinearCalibrator.hpp"
#include "SensorModel.hpp"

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

bool near(double actual, double expected) {
    return std::abs(actual - expected) < 1e-12;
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

void testWorkedExample() {
    // Design example in metres, deliberately supplied out of order.
    const std::vector<CalibrationPoint> points{
        {0.054, 0.05}, {0.106, 0.10}, {0.161, 0.15}, {0.272, 0.25},
        {0.215, 0.20}, {0.328, 0.30}, {0.385, 0.35}, {0.443, 0.40}
    };
    const PiecewiseLinearCalibrator calibrator(points);
    for (const auto& point : points) {
        const auto result = calibrator.correctReading(point.measured);
        check(result.distance == point.reference && !result.extrapolated,
              "Every knot including each endpoint must map exactly");
    }
    check(near(calibrator.correct(0.240), 0.2219298245614035),
          "24 cm should interpolate to about 22.19 cm");
}

void testRangeAndGaps() {
    const PiecewiseLinearCalibrator calibrator({{0.01, 0.0}, {0.11, 0.1}, {0.31, 0.2}});
    const auto low = calibrator.correctReading(-0.01);
    const auto high = calibrator.correctReading(0.41);
    check(low.extrapolated && near(low.distance.value(), -0.02), "Extend first segment");
    check(high.extrapolated && near(high.distance.value(), 0.25), "Extend last segment");
    const auto zero = calibrator.correctReading(0.0);
    check(zero.extrapolated && near(zero.distance.value(), -0.01), "Zero is a valid input");

    MovingAverageFilter filter(2);
    filter.update(0.01);
    const auto combined = calibrator.correctReading(filter.update(0.31));
    check(!combined.extrapolated && near(combined.distance.value(), 0.125),
          "Correct the mean, which can differ from averaging corrected readings");
    const auto missing = calibrator.correctReading(std::nullopt);
    check(!missing.distance && !missing.extrapolated, "Missing echo stays missing");
    check(calibrator.correctReading(filter.update(std::nullopt)).distance == 0.2,
          "A remaining echo can support the combined estimate");
    check(!calibrator.correctReading(filter.update(std::nullopt)).distance,
          "An empty window has no combined estimate");
}

void testValidation() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    expectInvalid([] { PiecewiseLinearCalibrator c({}); });
    expectInvalid([] { PiecewiseLinearCalibrator c({{0.0, 0.0}}); });
    expectInvalid([] { PiecewiseLinearCalibrator c({{0.1, 0.0}, {0.1, 0.1}}); });
    expectInvalid([] { PiecewiseLinearCalibrator c({{0.0, 0.1}, {0.2, 0.1}}); });
    expectInvalid([] { PiecewiseLinearCalibrator c({{0.1, 0.2}, {0.2, 0.1}}); });
    expectInvalid([] { PiecewiseLinearCalibrator c({{0.0, -0.1}, {0.1, 0.1}}); });
    expectInvalid([&] { PiecewiseLinearCalibrator c({{nan, 0.0}, {0.2, 0.1}}); });
    expectInvalid([&] { PiecewiseLinearCalibrator c({{0.0, 0.0}, {0.2, inf}}); });
    const PiecewiseLinearCalibrator c({{-0.01, 0.0}, {0.09, 0.1}});
    check(near(c.correct(0.0), 0.01), "Measured calibration points can be negative");
    expectInvalid([&] { c.correct(nan); });
    expectInvalid([&] { c.correctReading(inf); });
}

void testPointSpacing() {
    // Isolate interpolation error from sampling noise and filter delay.
    SensorConfig config;
    config.noiseStdDev = 0.0;
    config.quadratic = 0.10;
    config.offset = 0.002;
    SensorModel sensor(config);
    std::vector<CalibrationPoint> points;
    for (int cm = 0; cm <= 40; cm += 5) {
        const double reference = cm / 100.0;
        points.push_back({sensor.measure(reference).rawDistance.value(), reference});
    }
    const PiecewiseLinearCalibrator coarse({points.front(), points.back()});
    const PiecewiseLinearCalibrator fine(points);
    for (int mm = 25; mm < 400; mm += 50) {
        const double truth = mm / 1000.0;
        const double raw = sensor.measure(truth).rawDistance.value();
        const double error = std::abs(fine.correct(raw) - truth);
        check(error < 0.000063, "Midpoint error should stay below 0.063 mm");
        check(error < std::abs(coarse.correct(raw) - truth), "Finer grid should reduce curvature error");
        check(error < std::abs(raw - truth), "Correction should reduce systematic bias");
    }
}
} // namespace

int main() {
    try {
        testWorkedExample();
        testRangeAndGaps();
        testValidation();
        testPointSpacing();
        std::cout << "Calibration example, extrapolation, gaps, validation and spacing passed.\n";
    } catch (const std::exception& error) {
        std::cerr << "Calibration test failed: " << error.what() << '\n';
        return 1;
    }
}
