#include "registration_core.hpp"
#include <iostream>

using namespace gos6d;
static int checks=0;
static void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
static RegistrationDecision feed(RegistrationCore& core,int frame,double z,
                                 const std::string& name="world",bool identity=true,double pose_x=0.,
                                 Eigen::Vector4d q={0,0,0,1}){
  Points points;for(int x=0;x<20;++x)for(int y=0;y<20;++y)points.emplace_back(.06*x,.06*y,z);
  auto c=std::make_shared<RegistrationCloud>();c->stamp=100.+frame*.1;c->frame=name;c->decode=[points](){return points;};
  auto o=std::make_shared<RegistrationOdom>();o->stamp=c->stamp;o->position.x()=pose_x;o->q=q;
  core.add_cloud(c);core.add_odom(o);return core.forward(c->stamp+.01,[identity](){return identity;});
}
int main(){try{
  RegistrationCore baseline;
  for(int i=1;i<=39;++i)feed(baseline,i,0.);
  check(baseline.state.forwarded>0,"normal input publishes");
  auto brief=baseline;
  check(feed(brief,40,.18).reason=="registration_residual","bad checked frame rejected");
  const auto before=brief.state.forwarded;
  feed(brief,41,0.);
  check(brief.state.quality_ok,"next good frame rechecked immediately");
  feed(brief,42,0.);feed(brief,43,0.);
  check(brief.state.forwarded==before+1,"existing three-frame confidence resumes output");
  auto prolonged=baseline;
  const auto saved=prolonged.state.reference;
  for(int i=40;i<=140;++i)
    check(feed(prolonged,i,.18).reason=="registration_residual","each recovery frame independently rejected");
  check(prolonged.state.forwarded==baseline.state.forwarded,"bad frames never published");
  check(prolonged.state.reference.size()==saved.size(),"reference retained beyond normal expiry");
  bool unchanged=true;for(const auto& v:saved){auto it=prolonged.state.reference.find(v.first);
    unchanged=unchanged&&it!=prolonged.state.reference.end();
    if(it!=prolonged.state.reference.end())unchanged=unchanged&&it->second.second==v.second.second&&it->second.first==v.second.first;}
  check(unchanged,"rejected frames never refresh reference geometry or age");
  check(feed(prolonged,141,0.,"bad_frame").reason=="frame","frame protection retained");
  check(feed(prolonged,142,0.,"world",false).reason=="publisher_identity","identity protection retained");
  for(int i=143;i<=145;++i)feed(prolonged,i,0.);
  check(prolonged.state.quality_ok&&prolonged.state.forwarded==baseline.state.forwarded+1,"healthy return recovers without restart");
  bool refreshed=!prolonged.state.reference.empty();for(const auto& v:prolonged.state.reference)refreshed=refreshed&&v.second.second>=143;
  check(refreshed,"reference rolls forward after validation");
  check(prolonged.state.blocked_reason.empty(),"residual rejection never latches process");
  auto moving=baseline;
  for(int i=40;i<=50;++i)
    check(feed(moving,i,.18,"world",true,(i-39)*.05).reason=="registration_residual",
          "motion during rejected frames still reaches geometry evaluation");
  for(int i=51;i<=53;++i)feed(moving,i,0.,"world",true,(i-39)*.05);
  check(moving.state.forwarded==baseline.state.forwarded+1 && moving.state.quality_ok,
        "validated geometry resumes despite accumulated motion since last accepted frame");
  auto stable=baseline;feed(stable,40,0.);
  auto jump=stable;
  check(feed(jump,41,.18,"world",true,.8).reason=="registration_residual",
        "translation jump triggers residual on nonperiodic frame");
  check(jump.state.forwarded==stable.state.forwarded,"bad jump frame not published");
  check(jump.state.reference==stable.state.reference,"bad jump does not contaminate reference");
  check(jump.state.input_position.x()==.8&&jump.state.input_pose_stamp>stable.state.input_pose_stamp,
        "residual rejection still advances input pose baseline");
  for(int i=42;i<=44;++i)feed(jump,i,0.,"world",true,.8);
  check(jump.state.forwarded==stable.state.forwarded+1,"valid geometry at changed pose recovers without restart");
  check(jump.state.pose_rechecks==stable.state.pose_rechecks+1,"rejected input pose does not keep triggering pose recheck");
  auto good_jump=stable;
  const auto checked=good_jump.state.quality_p95.size();
  check(feed(good_jump,41,0.,"world",true,.8).code==RegistrationDecision::Publish,
        "pose delta alone never rejects compatible geometry");
  check(good_jump.state.quality_p95.size()==checked+1,"compatible jump is actually rechecked");
  feed(good_jump,42,0.,"world",true,.81);
  check(good_jump.state.quality_p95.size()==checked+1,"following small input delta does not force another residual");
  const double half_angle=20.*std::acos(-1.)/360.;
  const Eigen::Vector4d turned(0,0,std::sin(half_angle),std::cos(half_angle));
  auto rotation=stable;
  check(feed(rotation,41,.18,"world",true,0.,turned).reason=="registration_residual",
        "rotation jump triggers residual on nonperiodic frame");
  auto sign=stable;
  feed(sign,41,0.,"world",true,0.,Eigen::Vector4d(0,0,0,-1));
  check(sign.state.quality_p95.size()==stable.state.quality_p95.size(),"quaternion sign is not a rotation jump");
  auto smooth=stable;
  for(int i=41;i<=49;++i)feed(smooth,i,0.,"world",true,(i-40)*.05);
  check(smooth.state.quality_p95.size()==stable.state.quality_p95.size(),
        "small adjacent movements do not accumulate into extra residual checks");
  auto malformed=stable;
  check(feed(malformed,41,0.,"world",true,.8,Eigen::Vector4d::Zero()).reason=="invalid_pose",
        "invalid quaternion still rejected");
  check(malformed.state.input_pose_stamp==stable.state.input_pose_stamp,
        "invalid input never replaces pose baseline");
  std::cout<<"REGISTRATION_RECOVERY_PASS checks="<<checks<<" no_ros_no_motors=true\n";
  return 0;
}catch(const std::exception& e){std::cerr<<"REGISTRATION_RECOVERY_FAIL "<<e.what()<<'\n';return 1;}}
