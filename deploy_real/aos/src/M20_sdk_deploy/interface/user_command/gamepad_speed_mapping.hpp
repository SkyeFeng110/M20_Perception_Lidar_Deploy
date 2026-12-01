#pragma once

namespace m20_gamepad {

inline constexpr float kMeasuredForwardFullScale = 0.49f;
inline constexpr float kMeasuredSideFullScale = 0.49f;
inline constexpr float kMeasuredYawFullScale = 0.49f;
inline constexpr float kForwardFullStickTarget = 1.5f;
inline constexpr float kSideFullStickTarget = 1.0f;
inline constexpr float kYawFullStickTarget = 1.0f;

inline float MapForwardInput(float input) {
    return input > 0.f ? input * (kForwardFullStickTarget / kMeasuredForwardFullScale) : input;
}

inline float MapSideInput(float input) {
    return input * (kSideFullStickTarget / kMeasuredSideFullScale);
}

inline float MapYawInput(float input) {
    return input * (kYawFullStickTarget / kMeasuredYawFullScale);
}

}
