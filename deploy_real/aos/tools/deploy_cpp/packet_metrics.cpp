// Bounded read-only timing against the production observation gate; no publishers.
#include "v11_observation_store.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <fstream>
#include <set>
#include <thread>
#include <chrono>
#include <iostream>
using Json=nlohmann::json;
using Clock=std::chrono::steady_clock;
double mono(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
Json distribution(std::vector<double> x){if(x.empty())return nullptr;std::sort(x.begin(),x.end());double sum=0;for(auto n:x)sum+=n;return {{"mean",sum/x.size()},{"p95",x[size_t(std::ceil(.95*x.size()))-1]},{"max",x.back()},{"min",x.front()}};}
int main(int argc,char**argv){try{
 if(argc!=3)throw std::runtime_error("SECONDS OUTPUT");int seconds=std::stoi(argv[1]);if(seconds<5||seconds>120)throw std::runtime_error("duration");
 std::ifstream exists(argv[2]);if(exists.good())throw std::runtime_error("output exists");
 const char* contract=getenv("M20_V11_FEATURE_CONTRACT");if(!contract)throw std::runtime_error("contract required");
 int n=1;rclcpp::init(n,argv);auto node=std::make_shared<rclcpp::Node>("m20_packet_timing_readonly");m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase);
 std::ofstream raw(std::string(argv[2])+".jsonl");if(!raw)throw std::runtime_error("raw output");
 uint64_t received=0,accepted=0,seq_first=0,seq_last=0;std::set<std::pair<std::string,uint64_t>>sources;std::vector<double>ages,gaps;double last=0;Json reasons=Json::object();
 auto sub=node->create_subscription<std_msgs::msg::String>("/M20_V11_STAIRCASE_PACKET",rclcpp::QoS(2).best_effort(),[&](std_msgs::msg::String::SharedPtr m){
  double now=mono(),wall=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();++received;bool ok=store.UpdatePacket(m->data,contract,wall,now,node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1);accepted+=ok;
  auto snapshot=store.Read(now);reasons[snapshot.reason]=reasons.value(snapshot.reason,uint64_t(0))+1;
  Json row={{"receipt_wall_s",wall},{"receipt_mono_s",now},{"accepted",ok},{"gate_reason",snapshot.reason}};
  try{auto p=Json::parse(m->data);auto seq=p.at("source_seq").get<uint64_t>();std::string epoch=p.at("epoch");sources.emplace(epoch,seq);if(received==1)seq_first=seq;seq_last=seq;double age=(wall-p.at("source_stamp_s").get<double>())*1000;ages.push_back(age);row["source_age_ms"]=age;row["packet"]=std::move(p);}catch(const std::exception&e){row["decode_error"]=e.what();}
  if(last>0)gaps.push_back((now-last)*1000);last=now;raw<<row.dump()<<'\n';
 });
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);auto start=mono();while(rclcpp::ok()&&mono()-start<seconds){executor.spin_some();std::this_thread::sleep_for(std::chrono::milliseconds(1));}
 bool unique=node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1;bool pass=received>=uint64_t(seconds*30)&&received==accepted&&unique&&store.Read(mono()).valid&&sources.size()>=size_t(seconds*5);raw.flush();pass=pass&&raw.good();
 Json result={{"pass",pass},{"scope","read_only_no_publishers"},{"seconds",seconds},{"received",received},{"accepted",accepted},{"unique_publisher",unique},{"unique_sources",sources.size()},{"source_seq_first",seq_first},{"source_seq_last",seq_last},{"source_age_ms",distribution(ages)},{"receipt_gap_ms",distribution(gaps)},{"gate_reasons",reasons}};
 std::ofstream output(argv[2]);output<<result.dump(2)<<'\n';output.flush();if(!output)throw std::runtime_error("summary output");std::cout<<result.dump()<<'\n';rclcpp::shutdown();return pass?0:1;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
