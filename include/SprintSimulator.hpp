#pragma once

#include <vector>

// A stride runs from one touchdown to the next touchdown of the same foot.
class SprintSimulator {
public:
    // Units: strides/s, metres, samples/s, seconds.
    SprintSimulator(double strideFrequency, double maxHeight,
                    double samplingRate, double contactTime = 0.0);

    // Ideal heel clearance in metres at time >= 0 seconds.
    double trueDistance(double time) const;

    // Sample at t = i / samplingRate for 0 <= t < duration (seconds).
    std::vector<double> generateSignal(double duration) const;

private:
    double stridePeriod_;
    double maxHeight_;
    double samplingRate_;
    double contactTime_;
};
