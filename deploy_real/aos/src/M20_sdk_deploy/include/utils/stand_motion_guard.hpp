#pragma once

#include <algorithm>
#include <cmath>

// A stand request is not acknowledged merely because its command was published.
// The joints must begin moving before the trajectory is allowed to continue.
namespace m20 {
inline bool StandMotionUnacknowledged(double elapsed_seconds,
                                     double trajectory_seconds,
                                     float commanded_travel_radians,
                                     float measured_travel_radians) {
    if (!std::isfinite(elapsed_seconds) || !std::isfinite(trajectory_seconds) ||
        !std::isfinite(commanded_travel_radians) ||
        !std::isfinite(measured_travel_radians) || trajectory_seconds <= 0.0) {
        return true;
    }
    const double acknowledgement_deadline =
        std::min(1.25, trajectory_seconds * 0.5);
    return elapsed_seconds >= acknowledgement_deadline &&
           commanded_travel_radians >= 0.30f &&
           measured_travel_radians < 0.05f;
}
}  // namespace m20
