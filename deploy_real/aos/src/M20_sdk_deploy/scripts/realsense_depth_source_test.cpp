#include "realsense_depth_source.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

int main() {
    RealSenseDepthSource source;
    RealSenseDepthSource::Snapshot snapshot;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (std::chrono::steady_clock::now() < deadline) {
        snapshot = source.GetSnapshot();
        if (snapshot.ready && snapshot.sample_count >= 30) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const bool finite = std::all_of(
        snapshot.observation.begin(), snapshot.observation.end(),
        [](float value) { return std::isfinite(value); });
    const bool bounded = finite && std::all_of(
        snapshot.observation.begin(), snapshot.observation.end(),
        [](float value) { return value >= -1.0001F && value <= 1.0001F; });
    const float valid_fraction = snapshot.observation[RealSenseDepthSource::kTensorDim];
    const float normalized_age = snapshot.observation[RealSenseDepthSource::kTensorDim + 1];

    std::cout << "source=" << snapshot.source_width << "x" << snapshot.source_height
              << " fov_deg=" << snapshot.horizontal_fov_degrees << "x"
              << snapshot.vertical_fov_degrees
              << " scale=" << snapshot.depth_scale << " m/unit\n"
              << "samples=" << snapshot.sample_count
              << " rate_hz=" << snapshot.sample_rate_hz
              << " max_gap_s=" << snapshot.max_sample_gap_seconds << "\n"
              << "dim=" << snapshot.observation.size()
              << " finite=" << finite << " bounded=" << bounded << "\n"
              << "valid_fraction=" << valid_fraction
              << " normalized_age=" << normalized_age
              << " ready=" << snapshot.ready << "\n";
    if (!snapshot.error.empty()) {
        std::cout << "last_error=" << snapshot.error << "\n";
    }

    if (!snapshot.ready || !finite || !bounded ||
        snapshot.source_width != RealSenseDepthSource::kCaptureWidth ||
        snapshot.source_height != RealSenseDepthSource::kCaptureHeight ||
        std::abs(snapshot.horizontal_fov_degrees -
            RealSenseDepthSource::kTrainingHorizontalFovDegrees) >
                RealSenseDepthSource::kFovToleranceDegrees ||
        std::abs(snapshot.vertical_fov_degrees -
            RealSenseDepthSource::kTrainingVerticalFovDegrees) >
                RealSenseDepthSource::kFovToleranceDegrees ||
        snapshot.sample_count < 30 || snapshot.sample_rate_hz < 8.0F ||
        snapshot.sample_rate_hz > 12.0F || snapshot.max_sample_gap_seconds > 0.25F ||
        valid_fraction < 0.50F || normalized_age >= 0.50F) {
        std::cout << "RESULT=FAIL\n";
        return 1;
    }
    std::cout << "RESULT=PASS\n";
    return 0;
}
