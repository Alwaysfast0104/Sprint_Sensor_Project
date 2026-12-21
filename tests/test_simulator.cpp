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

void testTrajectory() {
    const SprintSimulator sim(2.0, 0.40, 100.0, 0.10);
    check(sim.trueDistance(0.0) == 0.0, "Touchdown");
    check(sim.trueDistance(0.05) == 0.0, "Ground contact");
    check(sim.trueDistance(0.10) == 0.0, "Lift-off");
    check(near(sim.trueDistance(0.20), 0.20), "Ascent");
    check(near(sim.trueDistance(0.30), 0.40), "Peak");
    check(near(sim.trueDistance(0.40), 0.20), "Descent");
    check(sim.trueDistance(0.50) == 0.0, "Next touchdown");
    check(near(sim.trueDistance(0.80), 0.40), "Second peak");

    const SprintSimulator noContact(1.0, 0.60, 50.0);
    check(near(noContact.trueDistance(0.25), 0.30), "Quarter-period sine squared");
    check(near(noContact.trueDistance(0.50), 0.60), "Half-period peak");
}

void testSampling() {
    const SprintSimulator sim(2.0, 0.40, 100.0, 0.10);
    check(sim.generateSignal(0.0).empty(), "Empty interval");
    check(sim.generateSignal(0.001).size() == 1, "Include t = 0");
    check(sim.generateSignal(0.105).size() == 11, "Partial sampling interval");
    check(sim.generateSignal(0.07).size() == 7, "Exclude rounded endpoint");
    const auto signal = sim.generateSignal(1.0);
    check(signal.size() == 100, "One second at 100 Hz");
    check(near(signal[30], 0.40) && near(signal[80], 0.40), "Sampled peaks");
    for (std::size_t i = 0; i < signal.size(); ++i) {
        check(signal[i] >= 0.0 && signal[i] <= 0.40, "Height bounds");
        check(near(signal[i], sim.trueDistance(static_cast<double>(i) / 100.0)),
              "Sample index must match its timestamp");
    }
    const SprintSimulator slow(2.0, 0.40, 25.0, 0.10);
    check(slow.generateSignal(1.0).size() == 25, "Configurable sampling rate");
    check(near(slow.trueDistance(0.30), 0.40), "Continuous peak between samples");
}

void testInvalidInputs() {
    const double infinity = std::numeric_limits<double>::infinity();
    const double nan = std::numeric_limits<double>::quiet_NaN();
    expectInvalid([] { SprintSimulator(0.0, 0.40, 100.0); });
    expectInvalid([] { SprintSimulator(2.0, -0.1, 100.0); });
    expectInvalid([] { SprintSimulator(2.0, 0.40, 0.0); });
    expectInvalid([] { SprintSimulator(2.0, 0.40, 100.0, -0.01); });
    expectInvalid([] { SprintSimulator(2.0, 0.40, 100.0, 0.50); });
    expectInvalid([&] { SprintSimulator(nan, 0.40, 100.0); });
    expectInvalid([&] { SprintSimulator(2.0, infinity, 100.0); });
    const SprintSimulator sim(2.0, 0.40, 100.0);
    expectInvalid([&] { sim.trueDistance(-0.01); });
    expectInvalid([&] { sim.trueDistance(nan); });
    expectInvalid([&] { sim.generateSignal(-1.0); });
    expectInvalid([&] { sim.generateSignal(infinity); });
}
} // namespace

int main() {
    try {
        testTrajectory();
        testSampling();
        testInvalidInputs();
        std::cout << "Trajectory, sampling and input validation passed.\n";
    } catch (const std::exception& error) {
        std::cerr << "Simulator test failed: " << error.what() << '\n';
        return 1;
    }
}
