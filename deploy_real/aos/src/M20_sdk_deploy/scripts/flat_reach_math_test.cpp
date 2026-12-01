#include "m20_flat_reach70395.hpp"
#include "m20_flat_reach_scan.hpp"
#include "staircase_packet.hpp"
#include <fstream>
#include <sstream>
#include <iostream>
int main(int argc,char**argv){try{
 if(argc!=2)return 2;std::ifstream input(argv[1]);std::string line;unsigned cases=0;float maximum=0;
 while(std::getline(input,line)){
  std::istringstream row(line);std::array<float,16> raw{},q{},qd{},target{},history{};int flat=0;float command;
  for(auto&v:raw)row>>v;for(auto&v:q)row>>v;for(auto&v:qd)row>>v;row>>flat;
  for(int i=0;i<3;++i)row>>command;for(auto&v:target)row>>v;for(auto&v:history)row>>v;
  if(!row)throw std::runtime_error("fixture");const auto out=m20::flat70395::Process(raw,q,qd,flat);
  for(int i=0;i<16;++i){const float error=std::max(std::abs(out.target[i]-target[i]),std::abs(out.history[i]-history[i]));
   maximum=std::max(maximum,error);if(!std::isfinite(error)||error>2e-4f)throw std::runtime_error("source parity case "+std::to_string(cases)+" error "+std::to_string(error));}
  ++cases;
 }
 if(cases!=1024)throw std::runtime_error("case count");
 using namespace m20::flat_scan70395;std::array<float,315> heights{};std::array<double,315> stamps;stamps.fill(100.);
 auto scan=FromGrid(heights,stamps,100.,.3);
 auto packet=nlohmann::json{{"source_stamp_s",100.},{"flat_reach_scan",scan}};
 if(!Read(packet).flat)throw std::runtime_error("flat grid");
 heights[7]=.04f;packet["flat_reach_scan"]=FromGrid(heights,stamps,100.,.3);
 if(Read(packet).flat)throw std::runtime_error("nonflat grid");
 heights[7]=0;heights[8]=std::numeric_limits<float>::quiet_NaN();
 packet["flat_reach_scan"]=FromGrid(heights,stamps,100.,.3);
 if(Read(packet).flat||Read(packet).complete)throw std::runtime_error("missing grid cell");
 heights[8]=0;stamps[8]=99.6;packet["flat_reach_scan"]=FromGrid(heights,stamps,100.,.3);
 if(Read(packet).flat)throw std::runtime_error("expired cell");
 std::cout<<"FLAT_REACH_SOURCE_PARITY=PASS cases="<<cases<<" max_error="<<maximum<<" terrain_cases=4\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
