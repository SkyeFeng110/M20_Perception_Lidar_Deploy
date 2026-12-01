#pragma once
#include "geometry.hpp"
namespace gos6d::point_memory {
// The live scan keeps its own source deadline. This additional deadline only
// shortens the life of geometry reconstructed with an older world pointcloud.
inline double evidence_deadline(const Json& packet,const Json& profile,double wall){
    const bool enabled=profile.contains("point_memory")&&profile.at("point_memory").value("enabled",false);
    if(!enabled){
        if(packet.contains("point_memory")&&packet.at("point_memory").value("used_history",false))
            throw std::runtime_error("unexpected_point_memory");
        return 0.;
    }
    const auto& m=packet.at("point_memory");
    if(m.at("enabled")!=true||!m.at("used_history").is_boolean())throw std::runtime_error("point_memory_shape");
    if(!m.at("used_history").get<bool>())return 0.;
    if (profile.at("point_memory").value("mode",std::string()) == "model_height_grid_world_history") {
        const double limit=profile.at("point_memory").at("history_seconds");
        const double observed=m.at("observed_stamp_s"), expiry=m.at("expires_stamp_s");
        const double stamp=packet.at("source_stamp_s");
        if (m.at("mode")!="model_height_grid_world_history" || limit!=2. ||
            !std::isfinite(observed)||observed<=0||observed>=stamp||
            !std::isfinite(expiry)||std::abs(expiry-observed-limit)>1e-6||
            stamp>expiry||wall<observed-.05||
            m.at("current_source_stamp_s")!=packet.at("source_stamp_s")||
            m.at("current_source_seq")!=packet.at("source_seq")||
            m.at("epoch")!=packet.at("epoch"))
            throw std::runtime_error("height_grid_memory_evidence_invalid");
        return expiry;
    }
    const double limit=profile.at("point_memory").at("history_seconds");
    const double observed=m.at("observed_stamp_s"),expiry=m.at("expires_stamp_s"),stamp=packet.at("source_stamp_s");
    const auto original=m.at("observed_source_seq").get<uint64_t>(),current=packet.at("source_seq").get<uint64_t>();
    if(!std::isfinite(limit)||limit<=0||limit>3||!std::isfinite(observed)||observed<=0||
       !std::isfinite(expiry)||std::abs(expiry-observed-limit)>1e-6||
       !original||original>=current||!std::isfinite(stamp)||observed>=stamp||
       wall<observed-.05||stamp>=expiry||
       m.at("current_source_stamp_s")!=packet.at("source_stamp_s")||
       m.at("current_source_seq")!=packet.at("source_seq")||m.at("epoch")!=packet.at("epoch")||
       m.at("current_only_ground_support")!=true)
        throw std::runtime_error("point_memory_evidence_invalid");
    return expiry;
}
}
