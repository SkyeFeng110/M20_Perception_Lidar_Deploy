#include "m20_policy_runner.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=3)return 2;M20PolicyRunner runner("flat_reach_source_oracle",argv[1]);
 std::ifstream input(argv[2]);std::string line;unsigned cases=0;float maximum=0;
 constexpr int rp[16]={0,1,2,4,5,6,8,9,10,12,13,14,3,7,11,15};
 while(std::getline(input,line)){
  std::istringstream row(line);VecXf raw(16),q(16),qd(16),target(16),history(16);int flat=0;
  for(int i=0;i<16;++i)row>>raw(i);for(int i=0;i<16;++i)row>>q(i);for(int i=0;i<16;++i)row>>qd(i);row>>flat;
  UserCommand cmd{};float forward=0,side=0,turn=0;row>>forward>>side>>turn;
  cmd.forward_vel_scale=forward;cmd.side_vel_scale=side;cmd.turnning_vel_scale=turn;
  for(int i=0;i<16;++i)row>>target(i);for(int i=0;i<16;++i)row>>history(i);if(!row)throw std::runtime_error("fixture");
  RobotBasicState state;state.base_rot_mat.setIdentity();state.v11_valid=true;state.v11_age_seconds=0;
  state.v11_observation=VecXf::Zero(6);state.v11_flat_scan_available=true;state.v11_flat_terrain=flat;
  for(int i=0;i<16;++i){state.joint_pos(rp[i])=q(i);state.joint_vel(rp[i])=qd(i);}
  runner.OnEnter();runner.AfterInferenceForDiagnostics=[&](VecXf&a){a=raw;};
  auto verify=[&](){auto action=runner.getRobotAction(state,cmd);
   if(!action.ConvertToMat().allFinite())throw std::runtime_error("nonfinite");
   for(int i=0;i<16;++i){const auto actual=i<12?action.goal_joint_pos(rp[i]):action.goal_joint_vel(rp[i]);
    maximum=std::max(maximum,std::abs(actual-target(i)));if(std::abs(actual-target(i))>2e-4f)throw std::runtime_error("runner target parity");}
   if((runner.LastRawActionForDiagnostics()-history).cwiseAbs().maxCoeff()>2e-4f)throw std::runtime_error("runner history parity");
  };
  verify();runner.FinalizeAction(false);verify();
  if(!runner.LastObservationForDiagnostics().segment(41,16).isZero())throw std::runtime_error("discard advanced history");
  runner.FinalizeAction(true);runner.getRobotAction(state,cmd);
  if((runner.LastObservationForDiagnostics().segment(41,16)-history).cwiseAbs().maxCoeff()>2e-4f)throw std::runtime_error("committed history");
  runner.FinalizeAction(false);++cases;
 }
 if(cases!=1024)throw std::runtime_error("case count");
 std::cout<<"FLAT_REACH_NATIVE_RUNNER=PASS cases="<<cases<<" max_target_error="<<maximum<<" history_commit_and_rollback=PASS scope=no_motor_interfaces\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
