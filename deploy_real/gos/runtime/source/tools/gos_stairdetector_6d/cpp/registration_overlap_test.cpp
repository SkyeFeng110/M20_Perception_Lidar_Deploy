#include "registration_core.hpp"
#include <iostream>
using namespace gos6d;
static unsigned checks=0;
static void check(bool ok,const char* why){++checks;if(!ok)throw std::runtime_error(why);}
static Points scene(int novel=0,double z=0){
    Points points;
    for(int i=0;i<128;++i)
        points.emplace_back(i>=128-novel?2.+.01*(i%8):.08*(i%16),i>=128-novel?2.2:.08*(i/16),z);
    return points;
}
static RegistrationDecision feed(RegistrationCore& core,int frame,const Points& points,bool identity=true,double age=.01){
    auto c=std::make_shared<RegistrationCloud>();c->stamp=100.+frame*.1;c->decode=[points]{return points;};
    auto o=std::make_shared<RegistrationOdom>();o->stamp=c->stamp;
    core.add_cloud(c);core.add_odom(o);return core.forward(c->stamp+age,[identity]{return identity;});
}
int main(){try{
    const auto reference=scene();
    for(int novel:{0,8,12,25,26,64,128}){
        ResidualOverlap overlap;overlap.enabled=true;
        std::vector<DecisionResidualSample> samples;
        double d=residual_p95<float>(scene(novel),reference,.2,128,.95,&samples,&overlap);
        check(samples.size()==128,"preserve every sample including novel points");
        check(overlap.matches==std::size_t(128-novel),"actual correspondence count");
        check(std::isfinite(d)==(novel<=25),"80 percent overlap required");
        if(novel<=25)check(d==0,"unchanged overlapping geometry has zero error");
        if(novel>=8)check(!std::isfinite(residual_p95<float>(scene(novel),reference)),"baseline reproduces false rejection from new field of view");
    }
    for(double shift:{.151,.18,.25,.7}){
        ResidualOverlap overlap;overlap.enabled=true;
        double d=residual_p95<float>(scene(8,shift),reference,.2,128,.95,nullptr,&overlap);
        check(d>.15,"true displaced geometry never passes unchanged 0.15m threshold");
    }
    RegistrationCore legacy,fixed;legacy.spatial.enabled=fixed.spatial.enabled=false;
    fixed.profile.overlap_aware_residual=true;fixed.profile.quality_period=1;
    for(int i=1;i<=39;++i){feed(legacy,i,reference);feed(fixed,i,reference);}
    check(feed(legacy,40,scene(8)).reason=="registration_residual","full pipeline reproduces novel-view failure");
    check(feed(fixed,40,scene(8)).code==RegistrationDecision::Publish,"novel view no longer interrupts healthy registration");
    const auto before=fixed.state.reference;
    check(feed(fixed,41,scene(8,.18)).reason=="registration_residual","shifted geometry rejected during recovery");
    check(fixed.state.reference==before,"bad frame cannot refresh the reference");
    for(int i=42;i<=44;++i)feed(fixed,i,scene(8));
    check(fixed.state.quality_ok,"compatible return restores validated output");
    auto no_overlap=fixed;
    const auto saved=no_overlap.state.reference;
    for(int i=45;i<=150;++i)
        check(feed(no_overlap,i,scene(128,.7)).reason=="registration_overlap","missing overlap remains closed indefinitely");
    check(no_overlap.state.reference==saved,"low overlap never seeds its own successful reference");
    check(feed(no_overlap,151,scene(8),false).reason=="publisher_identity","publisher check retained");
    check(feed(no_overlap,152,scene(8),true,2.).reason=="stale","timestamp check retained");
    auto bad=scene();bad[0].x()=NAN;
    check(feed(no_overlap,153,bad).reason=="nonfinite_cloud","nonfinite cloud protection retained");
    // Only an explicit stopped-process restart may establish a new map epoch.
    RegistrationCore restarted;restarted.spatial.enabled=false;restarted.profile.overlap_aware_residual=true;restarted.profile.quality_period=1;
    for(int i=154;i<=185;++i)feed(restarted,i,scene(128,.7));
    check(restarted.state.forwarded>0,"new process independently warms a fresh reference");
    std::cout<<"REGISTRATION_OVERLAP=PASS checks="<<checks<<" novel_view_failure_reproduced=true stale_bad_pose_and_low_overlap_rejected=true no_ros_no_motors=true\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
