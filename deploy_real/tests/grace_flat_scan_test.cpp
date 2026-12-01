#include "v11_observation_store.hpp"
#include "perception_grace_limits.hpp"
#include <iostream>
using J=nlohmann::json;
static void check(bool b,const char*s){if(!b)throw std::runtime_error(s);}
int main(){try{
 using namespace m20::v11;std::array<float,315> heights{};std::array<double,315> stamps;stamps.fill(1000.);
 const auto flat=m20::flat_scan70395::FromGrid(heights,stamps,1000.,.3);
 J p={{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},
  {"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},{"epoch","flat-grace"},
  {"source_seq",1u},{"publish_seq",1u},{"source_stamp_s",1000.},{"features",std::array<float,6>{}},
  {"source_valid",true},{"processing_ok",true},{"valid",true},{"policy_input",true},
  {"tracker_applied",true},{"fixture",false},{"observation_status","no_stairs_detected"},{"flat_reach_scan",flat}};
 ObservationStore store(ObservationSource::Staircase,.3,m20::perception_limits::loss_timeout_s);
 check(store.UpdatePacket(J({{"schema",2},{"current",p},{"retained",nullptr}}).dump(),"v11_signed_edges_v2",1000.01,10.01,true),"seed");
 auto original=store.Read(10.02);check(original.flat_scan.flat&&original.lease.flat_scan_active,"fresh flat evidence absent");
 check(ClassifyLease(original.lease,original.steady_deadline_seconds,true,10.31)==LeaseStatus::GeometryExpired,"inflight surface survived source expiry");
 auto held=store.Read(10.31);check(held.valid&&held.selection==FeatureSelection::DegradedHold,"6D hold absent");
 check(!held.flat_scan.flat&&!held.lease.flat_scan_active,"2s grace extended the flat surface");
 check(ClassifyLease(held.lease,held.steady_deadline_seconds,true,10.32)==LeaseStatus::Ready,"held actor input unavailable");
 check(std::abs(held.steady_deadline_seconds-12.)<1e-8&&store.Read(held.steady_deadline_seconds-.001).valid&&
       !store.Read(held.steady_deadline_seconds).valid,"total2s deadline changed");
 p["publish_seq"]=2u;p["flat_reach_scan"]["flat"]=false;
 check(!store.UpdatePacket(J({{"schema",2},{"current",p},{"retained",nullptr}}).dump(),"v11_signed_edges_v2",1000.1,10.1,true),"contradictory flat admitted");
 check(!store.Read(10.11).valid,"malformed flat channel received grace");
 std::cout<<"GRACE2_FLAT_SCAN_EXPIRY=PASS fresh_0.3s_total_2s_inflight_expiry_hard_fault=PASS no_motor_io=true\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
