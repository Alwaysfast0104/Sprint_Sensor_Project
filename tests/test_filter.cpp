#include "MovingAverageFilter.hpp"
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

template <typename Filter>
void testWindow() {
    Filter filter(3);
    check(!filter.update(std::nullopt), "No initial echo");
    check(filter.update(-2.0) == -2.0, "Partial window preserves negative readings");
    check(filter.update(0.0) == -1.0, "A zero counts as a reading");
    check(filter.update(8.0) == 2.0, "First wrap replaces the missing slot");
    check(filter.update(std::nullopt) == 4.0, "A dropout still expires the oldest slot");
    check(filter.update(std::nullopt) == 8.0, "One remaining reading");
    check(!filter.update(std::nullopt), "All slots missing");
    check(filter.update(6.0) == 6.0, "First echo after a gap");
    filter.reset();
    check(!filter.update(std::nullopt), "Reset clears history");
    check(filter.update(4.0) == 4.0, "Fresh start after reset");

    Filter identity(1);
    check(identity.update(0.25) == 0.25, "N=1 passes a reading through");
    check(!identity.update(std::nullopt), "N=1 preserves missing echoes");
    check(identity.update(-0.01) == -0.01, "N=1 recovers immediately");
}

template <typename Filter>
void testValidation() {
    expectInvalid([] { Filter invalid(0); });
    expectInvalid([] { Filter invalid(-1); });
    Filter filter(2);
    filter.update(2.0);
    expectInvalid([&] { filter.update(std::numeric_limits<double>::infinity()); });
    expectInvalid([&] { filter.update(std::numeric_limits<double>::quiet_NaN()); });
    check(filter.update(4.0) == 3.0, "Invalid input must not advance the window");
}

void testAgreement() {
    SensorConfig config;
    config.quadratic = 0.10;
    config.offset = 0.002;
    config.missingProbability = 0.25;
    config.outlierProbability = 0.10;
    SensorModel sensor(config);
    const auto signal = SprintSimulator(2.0, 0.40, 100.0, 0.10).generateSignal(100.0);
    const auto readings = sensor.measureSignal(signal);
    for (int n : {1, 2, 3, 5, 7, 9, 11, 15, 21}) {
        NaiveMovingAverageFilter reference(n);
        MovingAverageFilter rolling(n);
        for (const auto& reading : readings) {
            const auto expected = reference.update(reading.rawDistance);
            const auto actual = rolling.update(reading.rawDistance);
            check(expected.has_value() == actual.has_value(), "Inconsistent empty window");
            if (expected) {
                check(near(*actual, *expected), "Rolling mean differs from direct sum");
            }
        }
    }
}

void testPeakAndDelay() {
    const auto signal = SprintSimulator(2.0, 0.40, 100.0, 0.10).generateSignal(0.5);
    double previousPeak = 1.0;
    for (int n : {1, 3, 5, 7, 9, 11, 15, 21}) {
        MovingAverageFilter filter(n);
        double peak = 0.0;
        std::size_t peakIndex = 0;
        for (std::size_t i = 0; i < signal.size(); ++i) {
            const double value = filter.update(signal[i]).value();
            if (value > peak) {
                peak = value;
                peakIndex = i;
            }
        }
        check(peak < previousPeak, "Larger windows flatten the clean stride peak");
        previousPeak = peak;
        const auto shift = static_cast<std::size_t>((n - 1) / 2);
        check(peakIndex == 30 + shift, "Peak timing on a symmetric stride");
        check(near(filter.groupDelaySeconds(100.0), static_cast<double>(shift) / 100.0),
              "Group delay in seconds");
    }
    MovingAverageFilter even(4);
    check(near(even.groupDelaySeconds(50.0), 0.030), "Half-sample delay for even N");
    expectInvalid([&] { even.groupDelaySeconds(0.0); });
    expectInvalid([&] { even.groupDelaySeconds(-1.0); });
    expectInvalid([&] { even.groupDelaySeconds(std::numeric_limits<double>::infinity()); });
    expectInvalid([&] { even.groupDelaySeconds(std::numeric_limits<double>::quiet_NaN()); });
}

void testNoiseReduction() {
    // At a fixed distance, independent noise variance should fall by a factor of N.
    SensorConfig config;
    SensorModel sensor(config);
    constexpr int n = 5;
    constexpr int count = 50000;
    MovingAverageFilter filter(n);
    double squaredError = 0.0;
    for (int i = 0; i < count; ++i) {
        const double estimate = filter.update(sensor.measure(0.2).rawDistance).value();
        if (i >= n - 1) {
            squaredError += (estimate - 0.2) * (estimate - 0.2);
        }
    }
    const double rms = std::sqrt(squaredError / (count - n + 1));
    check(std::abs(rms - config.noiseStdDev / std::sqrt(n)) < 0.0001,
          "Unexpected smoothing of independent Gaussian noise");
}
} // namespace

int main() {
    try {
        testWindow<NaiveMovingAverageFilter>();
        testWindow<MovingAverageFilter>();
        testValidation<NaiveMovingAverageFilter>();
        testValidation<MovingAverageFilter>();
        testAgreement();
        testPeakAndDelay();
        testNoiseReduction();
        std::cout << "Filter windows, validation, agreement, delay and noise reduction passed.\n";
    } catch (const std::exception& error) {
        std::cerr << "Filter test failed: " << error.what() << '\n';
        return 1;
    }
}
