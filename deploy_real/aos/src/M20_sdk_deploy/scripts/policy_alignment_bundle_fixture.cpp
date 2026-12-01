#ifndef M20_FSM_NO_MOTOR_TEST
#error This fixture uses diagnostic hooks and has no hardware interfaces.
#endif
#include "m20_policy_runner.hpp"
#include "v11_observation_store.hpp"
#include <iostream>
using namespace m20::v11;
using J=nlohmann::json;
using Event=m20::alignment::Event;
using Kind=m20::alignment::Kind;
static void require(bool yes,const char*message){if(!yes)throw std::runtime_error(message);}
static J measurement(double stamp,unsigned seq,unsigned publication,bool edge){
 return {{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},{"layout","B1,signedH1,D1,B2,signedH2,D2"},
  {"frame","gos_odom"},{"epoch","actual_schema2_runner_no_motor"},{"source_seq",seq},{"publish_seq",publication},{"source_stamp_s",stamp},
  {"features",edge?J::array({1.,.16,.5,1.,.15,.8}):J(Feature{})},{"source_valid",true},{"processing_ok",true},{"valid",true},
  {"policy_input",true},{"observation_status",edge?"stairs_detected":"no_stairs_detected"},{"tracker_applied",true},{"fixture",false}};
}
static J bundle(const J&current,const J&retained=J(),double expiry=0){
 return {{"schema",2},{"current",current},{"retained",retained.is_null()?J():J({{"packet",retained},{"expires_stamp_s",expiry}})}};
}
static bool update(ObservationStore&store,const std::string&wire,bool unique=true){
 const auto wall=m20::alignment::wall(),mono=m20::alignment::mono();std::uint64_t revision=0;
 const bool accepted=store.UpdatePacket(wire,"v11_signed_edges_v2",wall,mono,unique,&revision);const auto s=store.Read(mono);
 Event e;e.kind=Kind::Packet;e.update_revision=revision;e.unique_publisher=unique;e.wire_size=wire.size();e.snapshot_revision=s.lease.store_revision;
 e.source=s.source;e.mono_s=mono;e.wall_s=wall;e.accepted=accepted;
 const std::string contract="v11_signed_edges_v2";std::copy(contract.begin(),contract.end(),e.contract);m20::alignment::reason(e,s.reason);
 require(wire.size()<=16384,"fixture wire exceeds bounded trace");std::memcpy(e.wire,wire.data(),wire.size());m20::alignment::Journal::global().put(e);return accepted;
}
static RobotBasicState state(const ObservationSnapshot&s){
 RobotBasicState r;r.base_rot_mat.setIdentity();r.v11_source=s.source;r.v11_lease=s.lease;r.v11_valid=s.valid;
 r.v11_age_seconds=s.age_seconds;r.v11_steady_deadline_seconds=s.steady_deadline_seconds;r.v11_observation=VecXf::Zero(6);
 std::copy(s.features.begin(),s.features.end(),r.v11_observation.data());return r;
}
static CommitResult infer(ObservationStore&store,M20PolicyRunner&runner,LeaseStatus expected,std::uint64_t admitted){
 const auto s=store.Read(m20::alignment::mono());auto r=state(s);UserCommand command;command.forward_vel_scale=.2f;
 auto action=runner.getRobotAction(r,command);runner.RecordAlignmentInference(r);const auto mat=action.ConvertToMat();
 const auto result=store.GuardedCommit(CommitRequest{s.lease,s.steady_deadline_seconds,s.valid,admitted},
  []{return m20::alignment::mono();},[&](const CommitResult&g){
   require(runner.AttemptStatus()==LeaseStatus::Ready,"fault/expired inference reached publication");
   Event p;p.kind=Kind::Publish;p.inference_id=runner.AlignmentInferenceId();p.source=s.source;p.guard=g;p.admitted_fault_generation=g.admitted_fault_generation;p.policy_guarded=true;
   p.publish_begin_mono_s=m20::alignment::mono();
   for(int i=0;i<16;++i){const float dir=i%2?-1.f:1.f,offset=i*.01f;p.hardware_dir[i]=dir;p.hardware_offset[i]=offset;
    for(int k=0;k<5;++k){float v=mat(i,k);if(k==1)v=(v-offset)*dir;else if(k==3||k==4)v*=dir;p.command[i*5+k]=v;}}
   p.mono_s=m20::alignment::mono();p.wall_s=m20::alignment::wall();p.publish_duration_s=p.mono_s-p.publish_begin_mono_s;m20::alignment::Journal::global().put(p);
  });
 runner.FinalizeAction(result.committed);Event d;d.kind=Kind::Decision;d.inference_id=runner.AlignmentInferenceId();d.source=s.source;
 d.mono_s=m20::alignment::mono();d.wall_s=m20::alignment::wall();d.guard=result;d.admitted_fault_generation=admitted;d.policy_guarded=true;d.accepted=result.committed;
 m20::alignment::reason(d,result.committed?"policy_command_committed":result.status==LeaseStatus::GeometryExpired?"geometry_expired_discard":"source_or_inference_fault_damping");
 m20::alignment::Journal::global().put(d);require(result.status==expected,"unexpected guarded commit status");return result;
}
static void until(double mono){std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
 std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(mono))));}
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("usage: policy_alignment_bundle_fixture model.onnx NEW_CAPTURE.jsonl");
 setenv("M20_ALIGNMENT_TRACE_PATH",argv[2],1);setenv("M20_ALIGNMENT_SCOPE","actual_store_onnx_schema2_synthetic_dds_no_motor",1);
 setenv("M20_V11_FEATURE_CONTRACT","v11_signed_edges_v2",1);setenv("M20_POLICY_PATH",argv[1],1);
 (void)m20::alignment::Journal::global();M20PolicyRunner runner("schema2_alignment_no_motor",argv[1]);runner.OnEnter();
 ObservationStore store(ObservationSource::Staircase);unsigned publication=0,source=0;std::uint64_t admitted=0;
 const auto first_stamp=m20::alignment::wall();auto first=measurement(first_stamp,++source,++publication,true);
 require(update(store,bundle(first,first,first_stamp+.2).dump()),"first edge admitted");infer(store,runner,LeaseStatus::Ready,admitted);
 auto retained=first;retained["publish_seq"]=++publication;auto current=measurement(m20::alignment::wall(),++source,publication,false);
 require(update(store,bundle(current,retained,first_stamp+.2).dump()),"retained geometry admitted");infer(store,runner,LeaseStatus::Ready,admitted);
 until(store.Read(m20::alignment::mono()).geometry_deadline_seconds+.001);
 retained["publish_seq"]=++publication;current=measurement(m20::alignment::wall(),++source,publication,false);
 require(update(store,bundle(current,retained,first_stamp+.2).dump()),"expired retained geometry remains explicit");
 require(store.Read(m20::alignment::mono()).selection==FeatureSelection::ExpiredZero,"expired zero selected");infer(store,runner,LeaseStatus::Ready,admitted);
 const auto second_stamp=m20::alignment::wall();auto second=measurement(second_stamp,++source,++publication,true);
 require(update(store,bundle(second,second,second_stamp+.2).dump()),"new positive admitted");const auto deadline=store.Read(m20::alignment::mono()).geometry_deadline_seconds;
 runner.AfterInferenceForDiagnostics=[&](VecXf&){until(deadline+.001);};infer(store,runner,LeaseStatus::GeometryExpired,admitted);runner.AfterInferenceForDiagnostics={};
 second["publish_seq"]=++publication;current=measurement(m20::alignment::wall(),++source,publication,false);
 require(update(store,bundle(current,second,second_stamp+.2).dump()),"fresh health with expired geometry admitted");infer(store,runner,LeaseStatus::Ready,admitted);
 require(!update(store,"{bad"),"malformed source rejected");infer(store,runner,LeaseStatus::Fault,admitted);
 current=measurement(m20::alignment::wall(),++source,++publication,false);require(update(store,bundle(current).dump()),"healthy recovery admitted");runner.OnEnter();admitted=store.Read(m20::alignment::mono()).lease.fault_generation;infer(store,runner,LeaseStatus::Ready,admitted);
 current=measurement(m20::alignment::wall(),++source,++publication,false);require(!update(store,bundle(current).dump(),false),"publisher conflict rejected");infer(store,runner,LeaseStatus::Fault,admitted);
 current=measurement(m20::alignment::wall(),++source,++publication,false);require(update(store,bundle(current).dump()),"publisher recovery admitted");runner.OnEnter();admitted=store.Read(m20::alignment::mono()).lease.fault_generation;infer(store,runner,LeaseStatus::Ready,admitted);
 std::cout<<"SCHEMA2_ALIGNMENT_FIXTURE_PASS inferences=9 actual_store_onnx_guard synthetic_dds_no_motors\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
