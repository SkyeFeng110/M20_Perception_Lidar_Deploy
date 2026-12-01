#include "registration_core.hpp"
#include <iostream>
using namespace gos6d;
int main(){try{
    Points world;
    for(int x=-45;x<=75;++x)for(int y=-45;y<=45;++y)world.emplace_back(x*.06,y*.06,0.);
    for(int x=-30;x<=60;++x)for(int z=1;z<=20;++z)world.emplace_back(x*.06,2.4,z*.06);
    RegistrationCore core;core.spatial.enabled=false;core.profile.quality_period=1;core.profile.overlap_aware_residual=true;
    std::size_t rejected=0;double minimum_overlap=1.;
    for(int frame=1;frame<=430;++frame){
        const double t=std::max(0,frame-30)*.005;
        const Vec position(std::min(t,1.),.25*std::sin(t),.45);
        const double yaw=std::min(t,1.5);
        Points visible;
        for(const auto& p:world){
            const auto d=p-position;
            const double local_x=std::cos(yaw)*d.x()+std::sin(yaw)*d.y();
            const double local_y=-std::sin(yaw)*d.x()+std::cos(yaw)*d.y();
            if(local_x>.05&&local_x<3.&&std::abs(local_y)<local_x*1.3)visible.push_back(p);
        }
        auto c=std::make_shared<RegistrationCloud>();c->stamp=100.+frame*.1;c->decode=[visible]{return visible;};
        auto o=std::make_shared<RegistrationOdom>();o->stamp=c->stamp;o->position=position;
        o->q=Eigen::Vector4d(0,0,std::sin(yaw/2),std::cos(yaw/2));
        core.add_cloud(c);core.add_odom(o);auto decision=core.forward(c->stamp+.03,[]{return true;});
        if(decision.code==RegistrationDecision::Reject){++rejected;std::cerr<<"frame="<<frame<<" reason="<<decision.reason<<" overlap="<<core.state.overlap.fraction<<'\n';}
        if(core.state.quality_checks)minimum_overlap=std::min(minimum_overlap,core.state.overlap.fraction);
    }
    if(rejected||core.state.forwarded<400)throw std::runtime_error("legitimate moving view interrupted");
    std::cout<<"REGISTRATION_MOVING_VIEW=PASS frames=430 translation_m=1 yaw_rad=1.5 rejected="<<rejected
             <<" minimum_overlap="<<minimum_overlap<<" no_ros_no_motors=true scope=synthetic_consistent_world_and_changing_sensor_view\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
