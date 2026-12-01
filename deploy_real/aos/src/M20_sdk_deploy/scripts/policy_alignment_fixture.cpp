// Offline fixture: real runner/ONNX/store, synthetic states, ZERO ROS nodes or
// motor publishers. Simulated DDS rows are marked by fixture capture metadata.
#include "m20_policy_runner.hpp"
#include "v11_observation_store.hpp"
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("usage: policy_alignment_fixture model.onnx NEW_CAPTURE.jsonl");
 setenv("M20_ALIGNMENT_TRACE_PATH",argv[2],1);setenv("M20_ALIGNMENT_SCOPE","offline_fixture_no_motor",1);
 setenv("M20_V11_FEATURE_CONTRACT","v11_signed_edges_v2",1);setenv("M20_POLICY_PATH",argv[1],1);
 auto&journal=m20::alignment::Journal::global();
 M20PolicyRunner runner("alignment_fixture",argv[1]);runner.OnEnter();
 m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase);
 for(int tick=0;tick<24;++tick){
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  runner.OnEnter(); // independent bounded synthetic states; not a physics rollout
  auto mono=m20::alignment::mono(),wall=m20::alignment::wall();
  nlohmann::json p={{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},{"layout","B1,signedH1,D1,B2,signedH2,D2"},
   {"frame","gos_odom"},{"epoch","offline_fixture_no_motor"},{"source_seq",std::uint64_t(tick/5+1)},{"publish_seq",std::uint64_t(tick+1)},
   {"source_stamp_s",wall},{"features",{1.,.16,.5,1.,.15,.8}},{"source_valid",true},{"valid",true},{"policy_input",true},
   {"tracker_applied",true},{"fixture",false}};
  // Repeated source publications must retain the same acquisition timestamp.
  static double stamp=0;if(tick%5==0)stamp=wall;p["source_stamp_s"]=stamp;
  const auto wire=p.dump();bool admitted=store.UpdatePacket(wire,"v11_signed_edges_v2",wall,mono,true);
  if(!admitted)throw std::runtime_error("fixture packet rejected");auto snapshot=store.Read(mono);
  m20::alignment::Event e;e.kind=m20::alignment::Kind::Packet;e.source=snapshot.source;
  e.mono_s=mono;e.wall_s=wall;e.accepted=true;std::memcpy(e.wire,wire.data(),wire.size());journal.put(e);
  RobotBasicState state;state.base_rot_mat.setIdentity();state.v11_observation=VecXf::Zero(6);
  std::copy(snapshot.features.begin(),snapshot.features.end(),state.v11_observation.data());
  state.v11_source=snapshot.source;state.v11_valid=true;state.v11_age_seconds=snapshot.age_seconds;
  state.v11_steady_deadline_seconds=snapshot.steady_deadline_seconds;
  UserCommand uc;uc.forward_vel_scale=tick%3==0?0.f:.2f;
  auto action=runner.getRobotAction(state,uc);runner.RecordAlignmentInference(state);
  auto mat=action.ConvertToMat();e={};e.kind=m20::alignment::Kind::Publish;
  e.source=snapshot.source;e.inference_id=runner.AlignmentInferenceId();e.mono_s=m20::alignment::mono();e.wall_s=m20::alignment::wall();
  for(int i=0;i<16;++i){const float dir=i%2?-1.f:1.f,offset=i*.01f;
   e.hardware_dir[i]=dir;e.hardware_offset[i]=offset;
   for(int k=0;k<5;++k){float v=mat(i,k);if(k==1)v=(v-offset)*dir;else if(k==3||k==4)v*=dir;e.command[i*5+k]=v;}}
  journal.put(e);e.kind=m20::alignment::Kind::Decision;e.accepted=true;journal.put(e);
 }
 std::cout<<"24 actual ONNX/store/trace fixture inferences completed; no motor interfaces\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
