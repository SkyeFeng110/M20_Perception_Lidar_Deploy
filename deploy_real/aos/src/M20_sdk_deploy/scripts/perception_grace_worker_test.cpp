// Real actor/worker and publisher guard, compiled without hardware or UDP.
#define main unused_fsm_main
#include "staircase_fsm_no_motor_test.cpp"
#undef main
#include "perception_grace_limits.hpp"
static json measurement(double stamp,unsigned seq,unsigned pub,float height){
 return {{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},
  {"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},{"epoch","grace2-worker"},
  {"source_seq",seq},{"publish_seq",pub},{"source_stamp_s",stamp},
  {"features",height==0?json::array({0.,0.,0.,0.,0.,0.}):json::array({1.,height,.5,0.,0.,0.})},
  {"valid",true},{"source_valid",true},{"processing_ok",true},{"policy_input",true},
  {"observation_status",height==0?"no_stairs_detected":"stairs_detected"},{"tracker_applied",true},{"fixture",false}};
}
static json packet(const json&p){return {{"schema",2},{"current",p},{"retained",p["features"][0]==1?
 json{{"packet",p},{"expires_stamp_s",p["source_stamp_s"].get<double>()+.2}}:json(nullptr)}};}
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("CASE MODEL");const std::string name=argv[1];
 require(name=="ascent"||name=="descent"||name=="flat"||name=="recovery"||name=="hard_fault","case");
 const float h=name=="flat"?0.f:name=="descent"?-.16f:.16f;
 setenv("M20_POLICY_PATH",argv[2],1);setenv("M20_V11_FEATURE_CONTRACT","v11_signed_edges_v2",1);
 rclcpp::init(0,nullptr);
 json input={{"robot",{{"joint_pos",std::array<float,16>{}},{"joint_vel",std::array<float,16>{}},
  {"rpy",std::array<float,3>{}},{"omega",std::array<float,3>{}}}},{"recorded_6d",std::array<float,6>{}}};
 auto robot=std::make_shared<CaptureRobot>(input);auto user=std::make_shared<FixtureUser>();user->usr_cmd_->forward_vel_scale=.2f;
 robot->bundle_store=std::make_shared<m20::v11::ObservationStore>(m20::v11::ObservationSource::Staircase,.3,m20::perception_limits::loss_timeout_s);
 auto data=std::make_shared<ControllerData>();data->ri_ptr=robot;data->uc_ptr=user;
 auto control=std::make_shared<qw::RLControlState>(RobotName::M20,"grace2_worker",data);
 unsigned seq=0,pub=0;json original;
 auto fresh=[&](float height){original=measurement(m20::alignment::wall(),++seq,++pub,height);
  require(robot->bundle_store->UpdatePacket(packet(original).dump(),"v11_signed_edges_v2",m20::alignment::wall(),now(),true),"fresh measurement");};
 auto run=[&](double duration){const auto end=now()+duration;while(now()<end){control->Run();std::this_thread::sleep_for(std::chrono::milliseconds(5));}};
 fresh(h);control->OnEnter();
 struct Cleanup{std::shared_ptr<qw::RLControlState> c;~Cleanup(){c->OnExit();}}cleanup{control};
 run(.06);fresh(h);const auto deadline=now()+m20::perception_limits::loss_timeout_s;
 run(.35);require(!data->perception_fault_latched.load(),"0.3s expiry incorrectly latched");
 auto unavailable=original;unavailable["publish_seq"]=++pub;unavailable["features"]=std::array<float,6>{};
 for(const char*k:{"valid","source_valid","processing_ok","policy_input"})unavailable[k]=false;
 unavailable["observation_status"]="invalid";unavailable["reason"]="source_timeout";
 require(!robot->bundle_store->UpdatePacket(json({{"schema",2},{"current",unavailable},{"retained",nullptr}}).dump(),
  "v11_signed_edges_v2",m20::alignment::wall(),now(),true),"invalid source labelled healthy");
 user->usr_cmd_->forward_vel_scale=.35f;run(.15);
 require(robot->ReadV11Observation().lease.selection==m20::v11::FeatureSelection::DegradedHold,"not executing grace");
 control->OnExit();require(control->LastObservationAfterExitForDiagnostics()(6)==.35f,"live command lost");
 require(control->LastObservationAfterExitForDiagnostics()(58)==h,"signed held terrain lost");
 auto commands=robot->snapshot();require(commands.size()>10,"worker made no progress");
 for(auto&c:commands)require(!c.command.col(0).isZero(),"damping within short loss");
 control->OnEnter();
 if(name=="recovery"){
  fresh(-h);run(.1);control->OnExit();require(!data->perception_fault_latched.load(),"fresh recovery latched");
  require(control->LastObservationAfterExitForDiagnostics()(58)==-h,"new terrain not consumed");
 }else if(name=="hard_fault"){
  require(!robot->bundle_store->UpdatePacket("{}","v11_signed_edges_v2",m20::alignment::wall(),now(),true),"malformed admission");
  run(.04);require(data->perception_fault_latched.load(),"hard failure received grace");
 }else{
  run(std::max(0.,deadline-.04-now()));require(!data->perception_fault_latched.load(),"premature long-loss stop");
  run(.10);require(data->perception_fault_latched.load(),"2s deadline did not stop");
  auto rows=robot->snapshot();require(rows.back().command.col(0).isZero(),"long-loss did not publish damping");
  for(auto&c:rows)if(!c.command.col(0).isZero())require(c.mono<deadline+.01,"publication beyond 2s");
 }
 control->OnExit();rclcpp::shutdown();std::cout<<"GRACE2_ACTUAL_WORKER=PASS case="<<name<<" short_loss_actor_and_history_live=PASS no_motors=true\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
