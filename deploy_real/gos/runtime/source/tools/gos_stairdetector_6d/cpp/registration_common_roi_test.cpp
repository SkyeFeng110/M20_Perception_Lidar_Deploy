#include "registration_core.hpp"
#include "json.hpp"
#include <fstream>
#include <iostream>
using namespace gos6d;using J=nlohmann::json;
static void check(bool b,const char*s){if(!b)throw std::runtime_error(s);}
int main(int argc,char**argv){try{
 if(argc!=4)return 2;J scene,trigger,previous;std::ifstream(argv[1])>>scene;std::ifstream(argv[2])>>trigger;std::ifstream(argv[3])>>previous;
 Points src,ref;for(const auto&v:scene["source_roi"])src.emplace_back(v[0],v[1],v[2]);for(const auto&v:scene["reference"])ref.emplace_back(v[0],v[1],v[2]);
 const Vec pose(trigger["position"][0],trigger["position"][1],trigger["position"][2]);
 const Vec prior(previous["position"][0],previous["position"][1],previous["position"][2]);
 auto replay=[&](bool enabled,Points cloud,Vec current){
  RegistrationCore c;c.spatial.enabled=false;auto&p=c.profile;p.common_roi_quality=enabled;
  p.quality_period=1;p.overlap_aware_residual=true;p.residual_max=.5;
  auto&s=c.state;s.matched=6663;s.confidence=100;s.quality_ok=true;s.last_stamp=previous["source_stamp_s"];
  s.reference_position=prior;s.has_reference_position=true;
  for(const auto&v:ref)s.reference[cell<float>(v,p.reference_leaf)]={v,6663};
  auto msg=std::make_shared<RegistrationCloud>();msg->stamp=trigger["source_stamp_s"];msg->decode=[cloud]{return cloud;};
  auto odom=std::make_shared<RegistrationOdom>();odom->stamp=msg->stamp;odom->position=current;
  c.add_cloud(msg);c.add_odom(odom);const auto d=c.forward(msg->stamp+.04,[]{return true;});
  return std::make_pair(std::move(c),d.reason);
 };
 auto original=replay(false,src,pose);check(original.second=="registration_overlap"&&original.first.state.overlap.matches==102,"original incident not reproduced");
 auto fixed=replay(true,src,pose);check(fixed.second=="ok","fixed incident rejected");
 check(fixed.first.state.overlap.matches==128&&fixed.first.state.last_residual<.04,"fixed common residual");
 check(fixed.first.state.quality_current_roi_points==10220&&fixed.first.state.quality_common_roi_points==7489,"shared crop cardinality");
 check(fixed.first.state.reference_position==pose,"accepted full ROI reference did not advance");
 Points bad=src;for(auto&v:bad)v.z()+=.8;
 auto misregistered=replay(true,bad,pose);check(misregistered.second!="ok","misregistration hidden by common ROI");
 auto jumped=replay(true,src,prior+Vec(1.5,0,0));check(jumped.second=="registration_common_roi_insufficient","large lost comparison volume admitted");
 auto sparse=replay(true,Points(src.begin(),src.begin()+100),pose);check(sparse.second=="empty_roi","insufficient input admitted");
 RegistrationProfile p;auto q=common_roi_comparison(src,pose,prior,p);
 check(q.volume_fraction>.97&&q.volume_fraction<1.,"physical shared ROI fraction");
 std::cout<<"COMMON_ROI_REGISTRATION=PASS actual_incident=102/128_to_128/128 p95_m="<<fixed.first.state.last_residual
  <<" shared_points=7489/10220 geometry_fraction="<<q.volume_fraction
  <<" negatives=misregistration_large_jump_sparse no_ros_no_motors=true\n";
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
