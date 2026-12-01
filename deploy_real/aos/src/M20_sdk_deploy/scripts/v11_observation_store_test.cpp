#include "v11_observation_store.hpp"
#include <iostream>
#include <thread>
#include <atomic>
using nlohmann::json;
using namespace m20::v11;
static void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
int main() {
#ifdef M20_GOS_ONLY_CONTROL
    check(HardwareObservationSource(nullptr) == ObservationSource::Staircase, "GOS hardware default");
    check(HardwareObservationSource("staircase") == ObservationSource::Staircase, "explicit GOS");
    for (const char* value : {"legacy", "auto", ""}) {
        bool rejected=false;
        try { HardwareObservationSource(value); } catch(const std::invalid_argument&) { rejected=true; }
        check(rejected, "GOS hardware rejects alternate source");
    }
#else
    check(HardwareObservationSource(nullptr) == ObservationSource::Legacy, "independent legacy default");
    check(HardwareObservationSource("legacy") == ObservationSource::Legacy, "independent legacy selection");
#endif
    const std::string contract = "v11_signed_edges_v2";
    json p = {{"schema",1},{"source","gos_staircase"},{"contract",contract},
        {"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},
        {"valid",true},{"source_valid",true},{"policy_input",true},{"fixture",false},
        {"extrinsic_verified",true},{"height_verified",true},{"tracker_applied",true},
        {"flat_verified",false},{"epoch","A"},{"source_seq",1u},{"publish_seq",1u},
        {"source_stamp_s",1000.},{"features",{1.,.15,.4,1.,.15,.7}}};
    ObservationStore s(ObservationSource::Staircase);
    auto put = [&](const json& q, double wall=1000.1, double mono=10., bool unique=true) {
        return s.UpdatePacket(q.dump(),contract,wall,mono,unique);
    };
    check(put(p),"packet positive");
    auto snap = s.Read(10.);
    check(snap.valid && snap.features[2] == .4f && std::abs(snap.age_seconds-.1f)<1e-5f,
          "atomic feature/age snapshot");
    check(std::abs(snap.steady_deadline_seconds-10.2)<1e-5, "absolute deadline carried in snapshot");
    check(!s.Read(10.21).valid,"source deadline");
    auto uncommissioned=p;uncommissioned["extrinsic_verified"]=false;uncommissioned["height_verified"]=false;
    ObservationStore nonzero_scene(ObservationSource::Staircase);
    check(nonzero_scene.UpdatePacket(uncommissioned.dump(),contract,1000.1,10.,true),"uncommissioned nonzero observation accepted by actual store");
    check(nonzero_scene.Read(10.).valid&&nonzero_scene.Read(10.).features[0]==1,"calibration metadata does not zero the snapshot");
    check(!nonzero_scene.Read(10.21).valid,"uncommissioned source still expires");
    auto zero=p;zero["features"]={0.,0.,0.,0.,0.,0.};zero["processing_ok"]=true;zero["observation_status"]="no_stairs_detected";
    zero["extrinsic_verified"]=false;zero["height_verified"]=false;
    ObservationStore empty_scene(ObservationSource::Staircase);
    check(empty_scene.UpdatePacket(zero.dump(),contract,1000.1,10.,true),"healthy all-zero observation accepted by actual store");
    check(empty_scene.Read(10.).valid&&empty_scene.Read(10.).features==std::array<float,6>{},"valid zero snapshot");
    check(!empty_scene.Read(10.21).valid,"zero source still expires");
    check(!s.UpdateLegacy({1,.1f,.2f,0,0,0},true,10.22),"no legacy fallback");
    p["publish_seq"]=2u;
    check(!put(p,1000.1,10.21),"repeat cannot extend monotonic deadline");
    p["source_seq"]=2u;p["publish_seq"]=3u;p["source_stamp_s"]=1000.3;
    check(put(p,1000.4,10.3),"new source recovers expired source");
    auto q=p;q["fixture"]=true;
    check(!put(q,1000.4,10.3) && !s.Read(10.3).valid,"fixture rejected");
    check(!put(p,1000.4,10.3,false),"ambiguous publisher rejected");
    q=p;q["publish_seq"]=4u;q["valid"]=false;
    check(!put(q,1000.4,10.3),"preview rejected");
    q=p;q["source_valid"]=false;
    check(!put(q,1000.4,10.3),"invalid source rejected");
    q=p;q["epoch"]="B";
    check(!put(q,1000.4,10.3),"restart rejected");
    p["source_seq"]=3u;p["publish_seq"]=5u;p["source_stamp_s"]=1000.4;
    check(!put(p,1000.5,10.4),"old epoch cannot recover restart latch");
    const auto generation=s.Read(10.4).lease.fault_generation;
    s.Reset();
    check(!s.Read(10.4).valid && s.Read(10.4).features==std::array<float,6>{},"reset clears old admission and features");
    check(s.Read(10.4).lease.fault_generation>generation,"reset advances fault generation");
    q=p;q["epoch"]="B";
    check(put(q,1000.5,10.4),"explicit reset admits fresh new epoch without reconstructing store");
    bool threw=false;try { ParseObservationSource("auto"); } catch(...) { threw=true; }
    check(threw,"unknown source must fail closed");
    ObservationStore legacy(ObservationSource::Legacy);
    check(!legacy.UpdatePacket(p.dump(),contract,1000.5,10.4,true),"legacy rejects packet source");
    std::atomic<bool> done{false};
    std::thread writer([&] {
        for (int i=0;i<10000;++i) {
            const bool bit=i%2;
            legacy.UpdateLegacy(bit ? std::array<float,6>{1,.1f,.4f,0,0,0} :
                std::array<float,6>{0,0,0,0,0,0},bit,10.);
        }
        done=true;
    });
    bool consistent=true;
    do { const auto v=legacy.Read(10.1); if(v.valid && (v.features[0]!=1 || v.features[2]!=.4f)) consistent=false; }
    while(!done);
    writer.join();check(consistent,"torn validity/features under concurrent callbacks");
    check(!legacy.Read(10.31).valid,"legacy expiry");
    {
        auto edge=p;edge["source_seq"]=1u;edge["publish_seq"]=1u;
        edge["source_stamp_s"]=1000.;edge["processing_ok"]=true;
        edge["observation_status"]="stairs_detected";
        auto current=edge;current["source_seq"]=2u;current["source_stamp_s"]=1000.2;
        current["features"]=std::array<float,6>{};current["observation_status"]="no_stairs_detected";
        json bundle={{"schema",2},{"current",current},
            {"retained",{{"packet",edge},{"expires_stamp_s",1000.3}}}};
        ObservationStore paired(ObservationSource::Staircase);
        check(paired.UpdatePacket(bundle.dump(),contract,1000.29,20.,true),"schema2 health/geometry admission");
        auto old=paired.Read(20.),now=paired.Read(20.02);
        check(old.valid&&old.features[0]==1&&old.source.source_seq==1&&old.health_source.source_seq==2,"retained input provenance");
        check(now.valid&&now.features==std::array<float,6>{}&&now.selection==FeatureSelection::ExpiredZero,"geometry expiry does not expire healthy current source");
        check(old.steady_deadline_seconds<now.steady_deadline_seconds&&now.health_deadline_seconds==old.health_deadline_seconds,"fallback does not renew source health");
        check(paired.Read(20.,.02).selection==FeatureSelection::ExpiredZero,"inference horizon excludes near-expiry geometry");
        check(!paired.Read(now.health_deadline_seconds+.001).valid,"schema2 real source timeout");
        check(!paired.UpdatePacket(current.dump(),contract,1000.29,20.,true),"schema2 rejects schema downgrade");
        bundle["current"]["epoch"]="restart";
        bundle["retained"]["packet"]["epoch"]="restart";
        check(!paired.UpdatePacket(bundle.dump(),contract,1000.29,20.,true)&&paired.Read(20.).reason=="source_restart_requires_explicit_reset","schema2 restart latch");
        bundle["current"]["epoch"]=p["epoch"];bundle["retained"]["packet"]["epoch"]=p["epoch"];
        check(!paired.UpdatePacket(bundle.dump(),contract,1000.29,20.,true),"schema2 latch requires explicit reset");
        paired.Reset();
        check(!paired.Read(20.).valid,"reset alone cannot make schema2 valid");
        bundle["current"]["epoch"]="restart";
        bundle["retained"]["packet"]["epoch"]="restart";
        check(paired.UpdatePacket(bundle.dump(),contract,1000.29,20.,true),"schema2 reset admits new epoch");
        const auto selected=paired.Read(20.);
        CommitRequest request{selected.lease,selected.steady_deadline_seconds,selected.valid,selected.lease.fault_generation};
        int commits=0;
        check(paired.GuardedCommit(request,[]{return 20.;},[&](const auto&){++commits;}).committed,"pre-reset lease usable");
        paired.Reset();
        check(!paired.GuardedCommit(request,[]{return 20.;},[&](const auto&){++commits;}).committed,"reset cancels in-flight lease");
        auto bad=bundle;bad["current"]["source_valid"]=false;bad["retained"]=nullptr;
        check(!paired.UpdatePacket(bad.dump(),contract,1000.29,20.,true),"reset does not admit active source fault");
        paired.Reset();
        check(!paired.UpdatePacket(bundle.dump(),contract,1000.29,20.,false),"reset does not admit multiple publishers");
        paired.Reset();
        check(!paired.UpdatePacket(bundle.dump(),contract,1001.,20.,true),"reset does not admit stale source");
        paired.Reset();
        check(paired.UpdatePacket(bundle.dump(),contract,1000.29,20.,true),"same store recovers repeatedly");
        check(!paired.GuardedCommit(request,[]{return 20.;},[&](const auto&){++commits;}).committed && commits==1,
            "fresh data after reset cannot revive pre-reset command");
        const auto fresh=paired.Read(20.);
        request={fresh.lease,fresh.steady_deadline_seconds,fresh.valid,fresh.lease.fault_generation};
        check(paired.GuardedCommit(request,[]{return 20.;},[&](const auto&){++commits;}).committed && commits==2,
            "post-reset new inference can commit");
    }
    std::cout << "V11_OBSERVATION_STORE=PASS source_selection snapshot deadline preview fixture restart concurrency\n";
}
