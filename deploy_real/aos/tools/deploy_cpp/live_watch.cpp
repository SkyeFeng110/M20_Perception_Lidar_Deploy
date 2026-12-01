// Subscription-only display. No RobotInterface and no command publishers.
#include "v11_observation_store.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <drdds/msg/joints_data.hpp>
#include <chrono>
#include <iostream>
#include <thread>
using Json=nlohmann::json;
static double mono(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
static double wall(){return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("SECONDS (0=continuous, max120)");
 int seconds=std::stoi(argv[1]);if(seconds<0||seconds>120)throw std::runtime_error("duration");
 const char* contract=getenv("M20_V11_FEATURE_CONTRACT");if(!contract)throw std::runtime_error("contract required");
 int n=1;rclcpp::init(n,argv);auto node=std::make_shared<rclcpp::Node>("m20_live_6d_readonly");
 m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase);
 uint64_t received=0,accepted=0,joints=0,previous_packets=0,previous_joints=0;double last_packet=0,last_joint=0,max_temp=0;
 Json source_seq=nullptr,source_status=nullptr,producer_reason=nullptr;
 auto sub=node->create_subscription<std_msgs::msg::String>("/M20_V11_STAIRCASE_PACKET",rclcpp::QoS(2).best_effort(),[&](std_msgs::msg::String::SharedPtr m){
  ++received;last_packet=mono();accepted+=store.UpdatePacket(m->data,contract,wall(),last_packet,node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1);
  source_seq=source_status=producer_reason=nullptr;
  if(m->data.size()<=16384)try{auto p=Json::parse(m->data);source_seq=p.at("source_seq");source_status=p.at("observation_status");producer_reason=p.at("reason");}catch(const std::exception&){}
 });
 auto js=node->create_subscription<drdds::msg::JointsData>("/JOINTS_DATA",rclcpp::QoS(1).best_effort(),[&](drdds::msg::JointsData::SharedPtr m){
  ++joints;last_joint=mono();max_temp=0;for(auto&j:m->data.joints_data){double t=std::max(double(j.motion_temp),double(j.driver_temp));if(!std::isfinite(t)){max_temp=std::numeric_limits<double>::quiet_NaN();break;}max_temp=std::max(max_temp,t);}
 });
 std::cout<<"Read-only 6D monitor; features=[B1,H1,D1,B2,H2,D2]; ages in ms; joint_hz is measured feedback, not SDK-mode confirmation. Invalid features are null.\n"<<std::flush;
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);double start=mono(),last_display=start,next=start+1;
 while(rclcpp::ok()&&(!seconds||mono()-start<seconds)){
  executor.spin_some();double now=mono();if(now>=next){auto snapshot=store.Read(now);double dt=now-last_display;auto publishers=node->count_publishers("/M20_V11_STAIRCASE_PACKET");bool valid=snapshot.valid&&publishers==1;
   Json row={{"elapsed_s",std::round(now-start)},{"valid",valid},{"6D",valid?Json(snapshot.features):Json(nullptr)},{"gate",publishers==1?snapshot.reason:"publisher_not_unique"},{"source_status",source_status},{"producer_reason",producer_reason},{"source_seq",source_seq},{"source_age_ms",valid?Json(snapshot.age_seconds*1000):Json(nullptr)},{"packet_age_ms",last_packet?Json((now-last_packet)*1000):Json(nullptr)},{"packet_hz",(received-previous_packets)/dt},{"accepted_total",accepted},{"received_total",received},{"publishers",publishers},{"joint_hz",(joints-previous_joints)/dt},{"joint_age_ms",last_joint?Json((now-last_joint)*1000):Json(nullptr)},{"motor_temp_max_c",last_joint&&now-last_joint<1?Json(max_temp):Json(nullptr)}};
   std::cout<<row.dump()<<std::endl;previous_packets=received;previous_joints=joints;last_display=now;next=now+1;
  }std::this_thread::sleep_for(std::chrono::milliseconds(2));
 }
 bool valid=received>0&&store.Read(mono()).valid&&node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1;
 if(rclcpp::ok())rclcpp::shutdown();return !seconds||valid?0:1;
 }catch(const std::exception&e){std::cerr<<"LIVE_WATCH=FAIL "<<e.what()<<'\n';return 1;}}
