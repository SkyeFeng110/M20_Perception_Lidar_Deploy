#ifndef M20_FSM_NO_MOTOR_TEST
#error This fixture requires diagnostic-only hooks and has no motor interface.
#endif
#include "m20_policy_runner.hpp"
#include "v11_observation_store.hpp"
#include <iostream>
using namespace m20::v11;
using J=nlohmann::json;
static unsigned checks=0;
static void require(bool yes,const char* message) {
    ++checks;
    if(!yes) throw std::runtime_error(message);
}
static J packet(double stamp,unsigned seq,unsigned publication,bool edge) {
    return {{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},
        {"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},
        {"epoch","bundle_runner_no_motor"},{"source_seq",seq},{"publish_seq",publication},
        {"source_stamp_s",stamp},{"features",edge?J::array({1.,.16,.5,1.,.15,.8}):J(Feature{})},
        {"source_valid",true},{"processing_ok",true},{"valid",true},{"policy_input",true},
        {"observation_status",edge?"stairs_detected":"no_stairs_detected"},
        {"tracker_applied",true},{"fixture",false}};
}
static RobotBasicState state(const ObservationSnapshot& s) {
    RobotBasicState r;
    r.v11_source=s.source;r.v11_lease=s.lease;r.v11_valid=s.valid;
    r.v11_age_seconds=s.age_seconds;r.v11_steady_deadline_seconds=s.steady_deadline_seconds;
    r.v11_observation=VecXf::Zero(6);
    std::copy(s.features.begin(),s.features.end(),r.v11_observation.data());
    return r;
}
static void until(double t) {
    std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(t))));
}
int main(int argc,char** argv) { try {
    if(argc!=2)throw std::runtime_error("usage: policy_bundle_fixture model.onnx");
    setenv("M20_V11_FEATURE_CONTRACT","v11_signed_edges_v2",1);
    M20PolicyRunner runner("bundle_no_motor",argv[1]);runner.OnEnter();
    UserCommand command;command.forward_vel_scale=.2f;
    auto fresh=[](ObservationStore& store,double hold) {
        const auto wall=m20::alignment::wall(),mono=m20::alignment::mono();
        const auto p=packet(wall,1,1,true);
        const J wire={{"schema",2},{"current",p},
            {"retained",{{"packet",p},{"expires_stamp_s",wall+hold}}}};
        require(store.UpdatePacket(wire.dump(),"v11_signed_edges_v2",wall,mono,true),"admit fresh bundle");
        return state(store.Read(m20::alignment::mono()));
    };
    ObservationStore normal(ObservationSource::Staircase);
    auto r=fresh(normal,.2);
    runner.getRobotAction(r,command);
    require(runner.AttemptStatus()==LeaseStatus::Ready,"normal actual ONNX ready");
    const auto action_a=runner.LastRawActionForDiagnostics();runner.FinalizeAction(true);
    runner.getRobotAction(r,command);
    require(runner.LastObservationForDiagnostics().segment(41,16).isApprox(action_a,1e-6f),"committed history consumed");
    runner.FinalizeAction(false);
    runner.getRobotAction(r,command);
    require(runner.LastObservationForDiagnostics().segment(41,16).isApprox(action_a,1e-6f),"unpublished history rolled back");
    runner.FinalizeAction(false);

    ObservationStore late(ObservationSource::Staircase);
    auto expiring=fresh(late,.08);
    runner.AfterInferenceForDiagnostics=[&](VecXf&){until(expiring.v11_lease.geometry_deadline_s+.001);};
    runner.getRobotAction(expiring,command);
    require(runner.AttemptStatus()==LeaseStatus::GeometryExpired,"expires during actual ONNX attempt");
    runner.FinalizeAction(false);runner.AfterInferenceForDiagnostics={};
    require(runner.V11Status(expiring,m20::alignment::mono())==LeaseStatus::GeometryExpired,"Run gap is not source fault");
    auto zero=state(late.Read(m20::alignment::mono()));
    require(zero.v11_lease.selection==FeatureSelection::ExpiredZero,"store reselects derived zero");
    runner.getRobotAction(zero,command);
    require(runner.AttemptStatus()==LeaseStatus::Ready,"expired geometry permits fresh zero inference");
    require(runner.LastObservationForDiagnostics().tail(6).isZero(0),"forward actor really receives zero");
    require(runner.LastObservationForDiagnostics().segment(41,16).isApprox(action_a,1e-6f),"expired attempt did not advance history");
    runner.FinalizeAction(false);
    runner.getRobotAction(expiring,command);
    require(runner.AttemptStatus()==LeaseStatus::GeometryExpired,"old retained snapshot cannot infer as zero");
    runner.FinalizeAction(false);
    expiring.base_omega(0)=std::numeric_limits<float>::quiet_NaN();
    runner.getRobotAction(expiring,command);
    require(runner.AttemptStatus()==LeaseStatus::Fault,"NaN proprioception outranks geometry expiry");
    runner.FinalizeAction(false);

    ObservationStore nan(ObservationSource::Staircase);
    auto corrupt=fresh(nan,.08);
    runner.AfterInferenceForDiagnostics=[&](VecXf& a){until(corrupt.v11_lease.geometry_deadline_s+.001);a(0)=std::numeric_limits<float>::quiet_NaN();};
    runner.getRobotAction(corrupt,command);
    require(runner.AttemptStatus()==LeaseStatus::Fault,"NaN action outranks expiry");
    runner.FinalizeAction(false);runner.AfterInferenceForDiagnostics={};
    require(runner.V11Status(corrupt,corrupt.v11_lease.health_deadline_s)==LeaseStatus::Fault,"health equality is a true fault");
    ObservationStore overflow(ObservationSource::Staircase);
    auto large=fresh(overflow,.08);
    runner.AfterInferenceForDiagnostics=[&](VecXf& a){until(large.v11_lease.geometry_deadline_s+.001);a(15)=std::numeric_limits<float>::max();};
    runner.getRobotAction(large,command);
    require(runner.AttemptStatus()==LeaseStatus::Fault,"finite raw action overflow outranks geometry expiry");
    runner.FinalizeAction(false);runner.AfterInferenceForDiagnostics={};
    const auto generation=nan.Read(m20::alignment::mono()).lease.fault_generation;
    require(!nan.UpdatePacket("{bad","v11_signed_edges_v2",m20::alignment::wall(),m20::alignment::mono(),true),"malformed source rejected");
    const auto wall=m20::alignment::wall(),mono=m20::alignment::mono();
    J recover={{"schema",2},{"current",packet(wall,2,2,false)},{"retained",nullptr}};
    require(nan.UpdatePacket(recover.dump(),"v11_signed_edges_v2",wall,mono,true),"fresh source recovers store");
    auto recovered=nan.Read(mono);
    require(recovered.valid&&recovered.lease.fault_generation==generation+1,"intervening fault survives healthy recovery");
    auto invalid=state(recovered);invalid.v11_lease.health_deadline_s=0;
    require(runner.V11Status(invalid,mono)==LeaseStatus::Fault,"schema2 zero deadline is not legacy exemption");
    auto equality=corrupt.v11_lease;
    require(ClassifyLease(equality,corrupt.v11_steady_deadline_seconds,true,equality.geometry_deadline_s)==LeaseStatus::GeometryExpired,"geometry equality expires exactly");
    std::cout<<"POLICY_BUNDLE_PASS checks="<<checks<<" scope=actual_store_onnx_no_motors\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
