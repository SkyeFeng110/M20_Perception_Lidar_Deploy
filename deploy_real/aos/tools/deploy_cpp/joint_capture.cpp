// Bounded read-only command/feedback capture. Never creates a publisher.
#include <rclcpp/rclcpp.hpp>
#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/joints_data_cmd.hpp>
#include "json.hpp"
#include "capture_window.hpp"
#include <algorithm>
#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <thread>
using Json=nlohmann::json;
static double mono(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
int main(int argc,char**argv){try{
 const bool policy_commands=argc==4&&std::string(argv[1])=="--policy-commands";
 bool on_motion=argc==4&&(std::string(argv[1])=="--on-motion"||policy_commands);
 if(argc!=(on_motion?4:3))throw std::runtime_error("[--on-motion|--policy-commands] SECONDS OUTPUT_JSONL (5..120; read-only)");
 int seconds=std::stoi(argv[on_motion?2:1]);const char* output=argv[on_motion?3:2];
 if(seconds<5||seconds>120||std::filesystem::exists(output))throw std::runtime_error("duration or existing output");
 std::ofstream out(output);if(!out)throw std::runtime_error("output");
 int n=1;rclcpp::init(n,argv);auto node=std::make_shared<rclcpp::Node>("m20_joint_capture_readonly");
 uint64_t states=0,commands=0;Json last_state=nullptr,status_counts=Json::object();double start=mono(),last=0,last_command=0,last_temp=0;
 m20capture::Window window{start,double(seconds),-1.,on_motion};
 std::deque<Json> pending;uint64_t states_written=0,commands_written=0;
 auto persist=[&](const Json& row){out<<row.dump()<<'\n';if(row.at("kind")=="feedback")++states_written;else ++commands_written;if(!out||out.tellp()>64*1024*1024)throw std::runtime_error("capture write/quota failure");};
 auto qos=rclcpp::QoS(32).best_effort().durability_volatile();
 auto write=[&](const char*kind,const auto&msg,const Json&joints,bool motion){
  const auto now=mono();auto row=Json({{"kind",kind},{"receipt_mono_s",now},{"source_stamp_s",msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9},{"joints",joints}});
  if(on_motion&&window.trigger<0){
   pending.push_back(std::move(row));while(pending.size()>512||now-pending.front().at("receipt_mono_s").get<double>()>1.)pending.pop_front();
   if(window.observe(now,motion)){for(const auto& r:pending)persist(r);pending.clear();std::cout<<Json({{"phase","motion_triggered"},{"receipt_mono_s",now},{"record_seconds",seconds}}).dump()<<std::endl;}
  }else persist(row);
 };
 rclcpp::Subscription<drdds::msg::JointsData>::SharedPtr state;
 if(!policy_commands)state=node->create_subscription<drdds::msg::JointsData>("/JOINTS_DATA",qos,[&](drdds::msg::JointsData::SharedPtr m){
  Json rows=Json::array();last_temp=0;for(auto&j:m->data.joints_data){rows.push_back({{"position",j.position},{"velocity",j.velocity},{"torque",j.torque},{"status_word",j.status_word},{"motor_c",j.motion_temp},{"driver_c",j.driver_temp}});auto key=std::to_string(j.status_word);status_counts[key]=status_counts.value(key,uint64_t(0))+1;last_temp=std::max({last_temp,double(j.motion_temp),double(j.driver_temp)});}
  ++states;last=mono();last_state=rows;write("feedback",*m,rows,false);
 });
 auto command=node->create_subscription<drdds::msg::JointsDataCmd>("/JOINTS_CMD",qos,[&](drdds::msg::JointsDataCmd::SharedPtr m){
  Json rows=Json::array();for(auto&j:m->data.joints_data)rows.push_back({{"position",j.position},{"velocity",j.velocity},{"torque_ff",j.torque},{"kp",j.kp},{"kd",j.kd},{"control_word",j.control_word}});
  // This diagnostic's policy trigger is the current 35300 actor's kp=80
  // output, distinct from kp=100 stand-up. No command is created or sent.
  bool motion=policy_commands ? std::abs(m->data.joints_data[0].kp-80.f)<.01f :
    std::any_of(m->data.joints_data.begin(),m->data.joints_data.end(),[](const auto& j){return j.kp>0;});
  last_command=mono();
  ++commands;write("command",*m,rows,motion);
 });
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);
 if(on_motion)std::cout<<Json({{"phase","waiting_for_motion"},{"max_wait_seconds",600},{"pretrigger_seconds",1},{"pretrigger_max_frames",512},{"no_joint_commands",true}}).dump()<<std::endl;
 while(rclcpp::ok()&&window.active(mono())){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(1));}
 out.flush();bool pass=out.good()&&(!on_motion||window.trigger>=0)&&
  (policy_commands ? commands_written>=uint64_t(seconds*10)&&last_command>0&&mono()-last_command<.05 : states_written>=uint64_t(seconds*10)&&last>0&&mono()-last<.05);
 std::cout<<Json({{"pass",pass},{"scope","read_only_capture_not_motion_acceptance"},{"policy_commands_only",policy_commands},{"joint_order","raw DDS array; physical leg mapping requires independent verification"},{"states",states},{"commands_observed",commands},{"states_written",states_written},{"commands_written",commands_written},{"on_motion",on_motion},{"trigger_mono_s",window.trigger},{"status_word_counts",status_counts},{"last_max_temp_c",policy_commands?Json(nullptr):Json(last_temp)},{"last_feedback",last_state},{"raw",output}}).dump()<<'\n';
 rclcpp::shutdown();return pass?0:1;
 }catch(const std::exception&e){std::cerr<<"JOINT_CAPTURE=FAIL "<<e.what()<<'\n';return 1;}}
