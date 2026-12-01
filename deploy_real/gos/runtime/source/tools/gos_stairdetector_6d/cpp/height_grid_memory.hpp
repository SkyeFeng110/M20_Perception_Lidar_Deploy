#pragma once
#include "json.hpp"
#ifndef MODEL_HEIGHT_GRID_HEADER
#define MODEL_HEIGHT_GRID_HEADER "model_height_grid.hpp"
#endif
#include MODEL_HEIGHT_GRID_HEADER
#include <string>

namespace gos6d::height {
inline bool SkipRoiFrame(const Result& result) {
    return result.status == Status::RoiBudgetExceeded;
}

inline nlohmann::json MemoryEvidence(const Result& result, double acquisition,
                                     std::uint64_t seq, const std::string& epoch) {
    const bool edge = result.selection.features[0] || result.selection.features[3];
    const double observed = edge ? result.geometry_expires_stamp_s -
        ModelHeightGrid::kMaximumHistorySeconds : acquisition;
    return {{"enabled", true}, {"mode", "model_height_grid_world_history"},
        {"history_seconds", ModelHeightGrid::kMaximumHistorySeconds},
        {"used_history", edge && observed < acquisition},
        {"observed_stamp_s", observed},
        {"expires_stamp_s", result.geometry_expires_stamp_s},
        {"current_source_stamp_s", acquisition}, {"current_source_seq", seq},
        {"epoch", epoch}};
}
}
