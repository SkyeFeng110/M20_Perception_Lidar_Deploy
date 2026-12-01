// Offline only: exercise the actual runner against saved training-method outputs.
#include "m20_policy_runner.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
int main(int argc,char** argv){try{
 if(argc!=3)throw std::runtime_error("MODEL FIXTURE");
 M20PolicyRunner runner("saved_57298_target_limits",argv[1]);
 std::ifstream input(argv[2]);std::string line;unsigned cases=0;
 while(std::getline(input,line)){
  std::istringstream row(line);VecXf raw(16),expected_pos(12),expected_wheel(4),expected_history(16);
  UserCommand cmd{};for(int i=0;i<16;++i)row>>raw(i);
  float forward=0,side=0,turn=0;row>>forward>>side>>turn;
  cmd.forward_vel_scale=forward;cmd.side_vel_scale=side;cmd.turnning_vel_scale=turn;
  for(int i=0;i<12;++i)row>>expected_pos(i);
  for(int i=0;i<4;++i)row>>expected_wheel(i);
  for(int i=0;i<16;++i)row>>expected_history(i);
  if(!row)throw std::runtime_error("truncated fixture");
  RobotBasicState state;state.base_rot_mat.setIdentity();state.v11_valid=true;
  state.v11_age_seconds=0;state.v11_observation=VecXf::Zero(6);
  runner.OnEnter();runner.AfterInferenceForDiagnostics=[&](VecXf& a){a=raw;};
  auto action=runner.getRobotAction(state,cmd);
  if(!action.ConvertToMat().allFinite())throw std::runtime_error("nonfinite output");
  for(int leg=0;leg<4;++leg){
   for(int joint=0;joint<3;++joint)
    if(std::abs(action.goal_joint_pos(leg*4+joint)-expected_pos(leg*3+joint))>2e-6f)
     throw std::runtime_error("saved target mismatch case "+std::to_string(cases));
   if(std::abs(action.goal_joint_vel(leg*4+3)-expected_wheel(leg))>2e-6f)
    throw std::runtime_error("saved wheel mismatch");
  }
  if(!runner.LastRawActionForDiagnostics().isApprox(expected_history,2e-6f))
   throw std::runtime_error("executed history mismatch");
  runner.FinalizeAction(true);
  runner.AfterInferenceForDiagnostics=[](VecXf& a){a.setZero();};
  runner.getRobotAction(state,cmd);
  if(!runner.LastObservationForDiagnostics().segment(41,16).isApprox(expected_history,2e-6f))
   throw std::runtime_error("committed history not observed");
  runner.FinalizeAction(false);
  runner.getRobotAction(state,cmd);
  if(!runner.LastObservationForDiagnostics().segment(41,16).isApprox(expected_history,2e-6f))
   throw std::runtime_error("discarded candidate advanced history");
  runner.FinalizeAction(false);++cases;
 }
 if(cases!=32)throw std::runtime_error("fixture case count");
 std::cout<<"TRAINED_TARGET_LIMITS=PASS cases="<<cases<<" scope=no_motor_interfaces\n";
 return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
