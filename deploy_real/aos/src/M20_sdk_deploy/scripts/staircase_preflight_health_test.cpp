#include "staircase_preflight_health.hpp"
#include <iostream>
using namespace m20::v11;
using J=nlohmann::json;
static void check(bool ok,const char* why) { if(!ok)throw std::runtime_error(why); }
static J packet() {
    return {{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},
        {"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},
        {"valid",true},{"source_valid",true},{"policy_input",true},{"fixture",false},
        {"extrinsic_verified",true},{"height_verified",true},{"tracker_applied",true},
        {"processing_ok",true},{"observation_status","stairs_detected"},
        {"flat_verified",false},{"epoch","preflight-test"},{"source_seq",1u},
        {"publish_seq",1u},{"source_stamp_s",1000.},{"features",{1.,.15,.4,1.,.15,.7}}};
}
static void put(ObservationStore& store,PreflightHealth& health,const J& p,double wall,double mono) {
    health.Observe(store.Read(mono),mono,true);
    const bool ok=store.UpdatePacket(p.dump(),"v11_signed_edges_v2",wall,mono,true);
    check(ok,"fixture must be admitted");
    health.Packet(ok,store.Read(mono),mono,true);
}
int main() {try {
    auto p=packet();
    {
        ObservationStore s(ObservationSource::Staircase);PreflightHealth h;
        h.Observe(s.Read(9.),9.,false);check(!h.healthy()&&!h.failed(),"discovery is not readiness");
        put(s,h,p,1000.1,10.);h.Observe(s.Read(10.1),10.1,true);
        check(h.healthy(),"healthy source");
        h.Observe(s.Read(10.21),10.21,true);
        check(h.failed()&&h.reason()=="source_timeout","timer detects source silence");
    }
    {
        ObservationStore s(ObservationSource::Staircase);PreflightHealth h;
        put(s,h,p,1000.1,10.);
        auto next=p;next["source_seq"]=2u;next["publish_seq"]=2u;next["source_stamp_s"]=1000.3;
        // Both receipt callbacks accept, and no timer runs in the gap.
        // The recovering callback must still detect the old expired source.
        put(s,h,next,1000.31,10.21);
        check(s.Read(10.21).valid&&h.failed()&&h.reason()=="source_timeout",
            "recovery cannot erase intercallback gap");
    }
    {
        ObservationStore s(ObservationSource::Staircase);PreflightHealth h;
        auto current=p;current["source_seq"]=2u;current["source_stamp_s"]=1000.2;
        current["features"]=std::array<float,6>{};current["observation_status"]="no_stairs_detected";
        J bundle={{"schema",2},{"current",current},{"retained",{{"packet",p},{"expires_stamp_s",1000.3}}}};
        put(s,h,bundle,1000.29,20.);h.Observe(s.Read(20.02),20.02,true);
        check(s.Read(20.02).selection==FeatureSelection::ExpiredZero&&h.healthy(),
            "geometry fallback is healthy");
        h.Observe(s.Read(20.03),20.03,false);h.Observe(s.Read(20.04),20.04,true);
        check(h.failed()&&h.reason()=="ambiguous_publisher","publisher recovery cannot erase fault");
    }
    {
        ObservationStore s(ObservationSource::Staircase);PreflightHealth h;
        h.Packet(false,s.Read(1.),1.,true);put(s,h,p,1000.1,10.);
        check(h.failed(),"initial bad packet cannot recover preflight");
    }
    std::cout<<"PREFLIGHT_HEALTH=PASS healthy silence recovered_callback geometry_fallback publisher_latch bad_packet\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
