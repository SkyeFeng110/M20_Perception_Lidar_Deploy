#include "v11_observation_store.hpp"
#include "perception_grace_limits.hpp"
#include <fstream>
#include <iostream>
#include <vector>
using J=nlohmann::json;
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::ifstream input(argv[1]);std::string line;std::vector<J> packets;
 while(std::getline(input,line))packets.push_back(J::parse(line));
 if(packets.empty())throw std::runtime_error("missing packets");
 unsigned strict_faults=0,grace_faults=0,degraded_ticks=0;bool seeded=false;
 m20::v11::ObservationStore strict(m20::v11::ObservationSource::Staircase),fixed(m20::v11::ObservationSource::Staircase,.3,m20::perception_limits::loss_timeout_s);
 const auto first=packets.front();double now=first.at("mono_s");size_t i=0;
 while(now<=packets.back().at("mono_s").get<double>()){
  while(i<packets.size()&&packets[i].at("mono_s").get<double>()<=now){const auto&j=packets[i++];
   const auto accepted=strict.UpdatePacket(j.at("wire"),"v11_signed_edges_v2",j.at("wall_s"),j.at("mono_s"),true);
   fixed.UpdatePacket(j.at("wire"),"v11_signed_edges_v2",j.at("wall_s"),j.at("mono_s"),true);seeded|=accepted;
  }
  if(seeded){const auto old=strict.Read(now),s=fixed.Read(now);strict_faults+=!old.valid;grace_faults+=!s.valid;
   degraded_ticks+=s.selection==m20::v11::FeatureSelection::DegradedHold;
   if(s.valid&&s.flat_scan.flat&&now>=s.flat_scan.deadline)throw std::runtime_error("stale flat geometry");}
  now+=.005;
 }
 if(!strict_faults||grace_faults||!degraded_ticks)throw std::runtime_error("real incident replay failed");
 std::cout<<"ACTUAL_INCIDENT_GRACE_REPLAY=PASS packets="<<packets.size()<<" strict_fault_ticks="<<strict_faults
  <<" fixed_fault_ticks="<<grace_faults<<" degraded_ticks="<<degraded_ticks<<" tick_s=0.005 scope=no_motor_io\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
