#include <limits>
#include <iostream>

#include "stand_motion_guard.hpp"

int main() {
    using m20::StandMotionUnacknowledged;
    const bool pass =
        !StandMotionUnacknowledged(0.5, 2.5, 0.6f, 0.0f) &&
         StandMotionUnacknowledged(1.25, 2.5, 0.6f, 0.0f) &&
        !StandMotionUnacknowledged(1.25, 2.5, 0.6f, 0.1f) &&
        !StandMotionUnacknowledged(1.25, 2.5, 0.1f, 0.0f) &&
         StandMotionUnacknowledged(1.25, 2.5,
                                   std::numeric_limits<float>::quiet_NaN(), 0.0f);
    if (!pass) {
        std::cerr << "stand_motion_ack_gate=FAIL" << std::endl;
        return 1;
    }
    std::cout << "stand_motion_ack_gate=PASS" << std::endl;
}
