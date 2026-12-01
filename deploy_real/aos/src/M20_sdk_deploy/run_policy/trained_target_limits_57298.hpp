#pragma once
// Original 57298 saved training action postprocessing. Policy-order bounds.
#include "trained_execution_contract.hpp"
#include <algorithm>
#include <array>
namespace m20 { namespace target57298 {
inline constexpr std::array<float,16> lower = {-0.406000000f, -2.236000000f, -2.729000000f, -0.581000000f, -2.236000000f, -2.729000000f, -0.406000000f, -2.533000000f, -2.712000000f, -0.581000000f, -2.533000000f, -2.712000000f, -100.000000000f, -100.000000000f, -100.000000000f, -100.000000000f};
inline constexpr std::array<float,16> upper = {0.581000000f, 2.533000000f, 2.712000000f, 0.406000000f, 2.533000000f, 2.712000000f, 0.581000000f, 2.236000000f, 2.729000000f, 0.406000000f, 2.236000000f, 2.729000000f, 100.000000000f, 100.000000000f, 100.000000000f, 100.000000000f};
inline constexpr std::array<float,16> scale = {.125f,.25f,.25f,.125f,.25f,.25f,.125f,.25f,.25f,.125f,.25f,.25f,5.f,5.f,5.f,5.f};
inline float Bound(int policy_index, float requested) {
 return std::max(lower.at(policy_index),std::min(upper.at(policy_index),requested));
}
inline float History(int policy_index, float raw_clipped) {
 if(policy_index>=12)return raw_clipped;
 const float requested=raw_clipped*scale.at(policy_index)+m20::trained::default_policy.at(policy_index);
 const float bounded=Bound(policy_index,requested);
 return bounded==requested?raw_clipped:(bounded-m20::trained::default_policy.at(policy_index))/scale.at(policy_index);
}
}}
