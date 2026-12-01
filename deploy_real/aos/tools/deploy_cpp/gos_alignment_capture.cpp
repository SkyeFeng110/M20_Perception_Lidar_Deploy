// Passive GOS recorder. No publishers, no changes to the running perception.
#include "policy_alignment_trace.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <iostream>
#include <map>
using J=nlohmann::json;
int main(int argc,char**argv){try{
 if(argc!=4)throw std::runtime_error("usage: m20_gos_alignment_capture DDS.xml SECONDS NEW_CAPTURE.jsonl");
 const int seconds=std::stoi(argv[2]);if(seconds<1||seconds>1800)throw std::runtime_error("seconds must be 1..1800");
 setenv("ROS_DOMAIN_ID","0",1);setenv("ROS_LOCALHOST_ONLY","0",1);setenv("FASTRTPS_DEFAULT_PROFILES_FILE",argv[1],1);
 setenv("M20_ALIGNMENT_TRACE_PATH",argv[3],1);setenv("M20_ALIGNMENT_SCOPE","gos_passive_local_observer",1);
 auto&journal=m20::alignment::Journal::global();
 int count=1;rclcpp::init(count,argv);auto node=std::make_shared<rclcpp::Node>("m20_gos_alignment_capture");
 std::map<std::string,std::uint64_t>received,gaps,last_seq;std::uint64_t bad=0;
 std::vector<rclcpp::Subscription<std_msgs::msg::String>::SharedPtr>subs;
 for(const std::string topic:{"/M20_V11_STAIRCASE_PACKET","/M20_V11_STAIRCASE_PACKET_PREVIEW"}){
  subs.push_back(node->create_subscription<std_msgs::msg::String>(topic,rclcpp::QoS(8).best_effort(),[&,topic](std_msgs::msg::String::SharedPtr msg){
   m20::alignment::Event e;e.kind=m20::alignment::Kind::Packet;e.mono_s=m20::alignment::mono();e.wall_s=m20::alignment::wall();
   m20::alignment::reason(e,topic=="/M20_V11_STAIRCASE_PACKET"?"gos_formal_observed":"gos_reader_preview_observed");
   if(msg->data.size()>sizeof(e.wire)-1){++bad;return;}
   std::memcpy(e.wire,msg->data.data(),msg->data.size());e.accepted=true;journal.put(e);++received[topic];
   try{auto p=J::parse(msg->data);auto seq=p.at("publish_seq").get<std::uint64_t>();
    if(last_seq[topic]&&seq>last_seq[topic]+1)gaps[topic]+=seq-last_seq[topic]-1;
    if(last_seq[topic]&&seq<=last_seq[topic])++bad;last_seq[topic]=seq;
   }catch(...){++bad;}
  }));
 }
 const double start=m20::alignment::mono();
 while(rclcpp::ok()&&m20::alignment::mono()-start<seconds){rclcpp::spin_some(node);std::this_thread::sleep_for(std::chrono::milliseconds(1));}
 rclcpp::shutdown();const bool enough=received["/M20_V11_STAIRCASE_PACKET"]>=std::uint64_t(seconds*30);
 std::cout<<J({{"scope","GOS_local_subscription_no_motor_or_perception_publishers"},{"received",received},{"sequence_gaps",gaps},{"bad",bad},{"enough_formal_packets",enough},
  {"note","DDS observation gaps do not prove a sender gap; compare sender timing ring"}}).dump(2)<<'\n';return enough&&!bad?0:1;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
