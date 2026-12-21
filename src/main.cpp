#include "SprintSimulator.hpp"

#include <iomanip>
#include <iostream>

int main() {
    constexpr double strideFrequency = 2.0;  // Same-foot strides per second
    constexpr double maxHeight = 0.40;       // m
    constexpr double samplingRate = 100.0;   // Hz
    constexpr double contactTime = 0.10;     // s
    constexpr double duration = 1.0;         // s

    const SprintSimulator simulator(strideFrequency, maxHeight, samplingRate, contactTime);
    const auto signal = simulator.generateSignal(duration);

    std::cout << "Synthetic heel clearance (" << signal.size() << " samples)\n"
              << "Time (s)   Height (m)\n" << std::fixed << std::setprecision(4);
    for (std::size_t i = 0; i < signal.size(); ++i) {
        std::cout << std::setw(8) << static_cast<double>(i) / samplingRate
                  << std::setw(13) << signal[i] << '\n';
    }
}
