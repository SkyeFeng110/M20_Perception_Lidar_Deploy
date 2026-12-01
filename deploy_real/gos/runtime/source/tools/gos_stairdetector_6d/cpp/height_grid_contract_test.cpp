#define main grid_fixture_main
#include "model_height_grid_test.cpp"
#undef main
#include "direct_policy_packet.hpp"
#include "height_grid_memory.hpp"
int main() { try {
    ModelHeightGrid map;
    std::vector<WorldPoint> dense(20,{.451,.001,.16});
    map.Update(100,dense.data(),dense.size(),{},1);
    auto sparse=map.Update(100.1,dense.data(),1,{},1);
    Require(sparse.diagnostics.populated_cells==1,"sparse same-surface sample preserves historical surface");
    for(int i=0;i<120;++i) {
        auto r=map.Update(101+i*.02,dense.data(),dense.size(),{},1);
        Require(r.processing_ok(),"incremental map not limited by old scan queue");
    }
    ModelHeightGrid leased(FeatureMode::SignedEdges, 2., gos6d::height::HistoryMode::LatestObservedFineCell, .3);
    const auto terrain = Terrain();
    leased.Update(100, terrain.data(), terrain.size(), {}, 1);
    auto live = leased.Update(101.6, nullptr, 0, {}, 1);
    Require(live.selection.features[0] == 1, "history covers complete source window");
    auto expired = leased.Update(101.7, nullptr, 0, {}, 1);
    Require(expired.selection.features[0] == 0, "near-expiry evidence excluded before extraction");
    ModelHeightGrid invalid;
    invalid.Update(100, dense.data(), dense.size(), {}, 1);
    WorldPoint bad{0,0,std::numeric_limits<double>::quiet_NaN()};
    Require(!invalid.Update(200,&bad,1,{},1).processing_ok(), "invalid future source rejected");
    Require(invalid.Update(100.1,dense.data(),dense.size(),{},1).processing_ok(), "invalid future source does not poison timestamp");
    using gos6d::Json;
    Json profile={{"contract","v11_signed_edges_v2"},{"frame","gos_odom"},{"source_timeout_s",.3},{"publish_period_s",.02},{"wire_schema",2},{"stair_hold_s",.2},{"point_memory",{{"enabled",true},{"mode","model_height_grid_world_history"},{"history_seconds",2.}}}};
    for(auto feature : {m20::v11::Feature{},m20::v11::Feature{1,.16,.4,1,.15,.7},m20::v11::Feature{1,-.16,.4,1,-.15,.7}}) {
        for(bool history:{false,true}) {
            gos6d::DirectPolicyPacket sender(profile);
            Json packet={{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},{"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},{"epoch","fusion_test"},{"source_seq",2u},{"source_stamp_s",100.},{"source_valid",true},{"processing_ok",true},{"observation_status",feature[0]?"stairs_detected":"no_stairs_detected"},{"features",feature},{"valid",false},{"policy_input",false},{"fixture",false},{"tracker_applied",false},{"extrinsic_verified",false},{"height_verified",false},{"flat_verified",false}};
            packet["point_memory"]={{"enabled",true},{"mode","model_height_grid_world_history"},{"used_history",history},{"observed_stamp_s",99.},{"expires_stamp_s",101.},{"current_source_stamp_s",100.},{"current_source_seq",2u},{"epoch","fusion_test"}};
            Require(sender.ingest(packet,100.01,10.),"reader-shaped packet admitted by real sender");
            auto formal=sender.packet(100.01,10.);
            m20::staircase::PacketGate aos;
            Require(aos.Accept(formal.at("current").dump(),"v11_signed_edges_v2",100.01,10.,.3),"actual AOS packet gate accepts sender current");
            Require(aos.Feature()==feature,"no hidden feature change across producer consumer");
            ModelHeightGrid budget;
            budget.Update(100, terrain.data(), terrain.size(), {}, 1);
            std::vector<WorldPoint> oversized(ModelHeightGrid::kMaximumRoiPointsPerScan + 1, {.45, 0, .16});
            auto skipped = budget.Update(100.1, oversized.data(), oversized.size(), {}, 1);
            Require(skipped.status == gos6d::height::Status::RoiBudgetExceeded,
                    "dense current frame exceeds ROI budget");
            Require(gos6d::height::SkipRoiFrame(skipped), "ROI frame skipped instead of invalidating sender");
            auto held = sender.packet(100.11, 10.1).at("current");
            Require(aos.Accept(held.dump(), "v11_signed_edges_v2", 100.11, 10.1, .3),
                    "AOS accepts previous source through a skipped frame");
            Require(aos.Feature() == feature && held.at("source_stamp_s") == 100.,
                    "skip preserves six features and original source timestamp");
            auto resumed = budget.Update(100.2, terrain.data(), terrain.size(), {}, 1);
            Require(resumed.processing_ok() && !gos6d::height::SkipRoiFrame(resumed),
                    "normal frame resumes after budget skip");
            Require(sender.packet(100.31,10.3).at("current").at("valid")==false,
                    "repeated skips cannot refresh source lease");
            Require(!aos.Accept(sender.packet(100.31,10.3).at("current").dump(),
                    "v11_signed_edges_v2", 100.31, 10.3, .3),
                    "AOS rejects expired held source");
            WorldPoint invalid_point{0,0,std::numeric_limits<double>::quiet_NaN()};
            auto malformed = budget.Update(100.3, &invalid_point, 1, {}, 1);
            Require(!malformed.processing_ok() && !gos6d::height::SkipRoiFrame(malformed),
                    "malformed data is not silently skipped");
            Require(sender.packet(100.31,10.3).at("current").at("valid")==false,"history does not renew live source timeout");
        }
    }
    std::cout<<"FUSION_CONTRACT_PASS checks="<<checks<<"\n";
    return 0;
} catch(const std::exception& e) {std::cerr<<e.what()<<"\n";return 1;}}
