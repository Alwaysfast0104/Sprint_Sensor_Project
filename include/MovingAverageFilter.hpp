#pragma once

#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

// Call update once per timestamp, passing nullopt for a missing echo.
// Both versions average the available readings in the last N time slots.
// A window with no readings returns nullopt.
class NaiveMovingAverageFilter {
public:
    explicit NaiveMovingAverageFilter(int windowSize);

    // Reference implementation: sum the entire window on each update.
    std::optional<double> update(std::optional<double> reading);
    void reset();

private:
    std::size_t windowSize_;
    std::deque<std::optional<double>> window_;
};

class MovingAverageFilter {
public:
    explicit MovingAverageFilter(int windowSize);

    // The circular buffer is allocated once. Each update takes O(1) time.
    std::optional<double> update(std::optional<double> reading);
    void reset();

    // Theoretical group delay for a full window with no missing readings.
    double groupDelaySeconds(double samplingRate) const;

private:
    std::vector<std::optional<double>> buffer_;
    std::size_t next_ = 0;  // Slot to replace at the next timestamp
    std::size_t validCount_ = 0;
    double sum_ = 0.0;
};
