#include "current_cloud.hpp"
#include "registration_core.hpp"
#include <iostream>
#include <fstream>
using namespace gos6d;
struct Field {std::string name;uint32_t offset;uint8_t datatype;uint32_t count;};
struct Cloud {uint32_t width=3,height=2,point_step=20,row_step=68;bool is_bigendian=false;std::vector<Field> fields;
    std::vector<uint8_t> data;};
int main(int argc,char**argv){try{
    if(argc!=3)throw std::runtime_error("current_support_test GEOMETRY DETECTOR");
    Json profile,parameters;std::ifstream(argv[1])>>profile;std::ifstream(argv[2])>>parameters;profile["current_support_geometry"]=true;GeometryConfig cfg(profile);
    int checks=0;auto check=[&](bool value,const char* message){++checks;if(!value)throw std::runtime_error(message);};
    auto invalid=[&](const auto& operation,const char* message){bool rejected=false;try{operation();}catch(const std::invalid_argument&){rejected=true;}check(rejected,message);};
    auto cloud=[](bool big){Cloud c;c.is_bigendian=big;c.fields={{"x",0,7,1},{"y",4,7,1},{"z",8,7,1},{point_role_field,16,2,1}};c.data.resize(128);
        for(size_t i=0;i<6;++i){auto* bytes=c.data.data()+(i/3)*c.row_step+(i%3)*c.point_step;float xyz[3]={float(i),float(i+.25),-.54f};
            for(int k=0;k<3;++k){uint32_t u;std::memcpy(&u,xyz+k,4);const uint16_t one=1;const bool host=*(reinterpret_cast<const uint8_t*>(&one))==0;if(big!=host)u=__builtin_bswap32(u);std::memcpy(bytes+k*4,&u,4);}bytes[16]=uint8_t(i%3+1);}
        return c;};
    for(bool big:{false,true}){const auto c=cloud(big);const auto result=decode_current_cloud(c,true);
        check(result.policy.size()==4&&result.support.size()==4,"role split with endian and row padding");
        check(result.all.size()==6&&result.all[0].x()==0&&result.all[5].x()==5,"all-point stream preserves each point once");
        check(result.policy[1].x()==2&&result.support[0].x()==1&&result.policy[3].x()==5,"original point values/order preserved");}
    invalid([&]{auto c=cloud(false);c.fields.pop_back();decode_current_cloud(c,true);},"missing role must fail");
    invalid([&]{auto c=cloud(false);decode_current_cloud(c,false);},"old consumer must reject new cloud");
    invalid([&]{auto c=cloud(false);c.fields.push_back(c.fields.back());decode_current_cloud(c,true);},"duplicate role must fail");
    invalid([&]{auto c=cloud(false);c.fields.back().datatype=7;decode_current_cloud(c,true);},"wrong role datatype must fail");
    invalid([&]{auto c=cloud(false);c.fields.back().offset=20;decode_current_cloud(c,true);},"role offset overflow must fail");
    invalid([&]{auto c=cloud(false);c.fields.back().offset=2;decode_current_cloud(c,true);},"role XYZ overlap must fail");
    for(int mask:{0,4,255})invalid([&]{auto c=cloud(false);c.data[16]=mask;decode_current_cloud(c,true);},"illegal role must fail");
    invalid([&]{auto c=cloud(false);c.data.pop_back();decode_current_cloud(c,true);},"truncated padded cloud must fail");
    auto c=cloud(false);c.fields.pop_back();check(decode_current_cloud(c,false).policy.size()==6,"legacy cloud explicitly admitted only in old mode");
    Points strip;for(int i=0;i<100;++i){double x=.40+.08*i/99.;strip.emplace_back(x,4*(x-.44),-.54);}
    auto f=fit(strip,2,cfg);check(f.valid&&span(f.points,0)>=cfg.x_span&&span(f.points,1)>=cfg.y_span&&f.coefficients.head<2>().norm()<cfg.max_slope,"negative control fools old spans");
    check(!plane_support_quality(f,cfg,Eigen::Vector2d::Zero()).valid,"rank-two diagonal support rejected");
    for(int i=0;i<100;++i)strip.push_back(strip[i]);check(!plane_support_quality(fit(strip,2,cfg),cfg,Eigen::Vector2d::Zero()).valid,"duplicates do not repair missing 2D support");
    Points broad;for(int ix=0;ix<=20;++ix)for(int iy=0;iy<=24;++iy)broad.emplace_back(-.4+.8*ix/20.,-.3+.6*iy/24.,-.54);
    auto broad_fit=fit(broad,2,cfg);check(plane_support_quality(broad_fit,cfg,Eigen::Vector2d::Zero()).valid,"broad current floor accepted");
    check(!plane_support_quality(broad_fit,cfg,Eigen::Vector2d(100,0)).valid,"unbounded plane extrapolation rejected");
    auto scene=[&](double first,double depth=.3){Points p;auto plane=[&](double lo,double hi,double z){for(int i=0;i<=20;++i)for(int j=0;j<=24;++j)p.emplace_back(lo+(hi-lo)*i/20.,-.3+.6*j/24.,z);};
        plane(first+.04,first+depth-.04,-.38);plane(first+depth+.04,first+depth+.26,-.23);
        for(int k=0;k<=24;++k)for(int j=0;j<=24;++j){p.emplace_back(first,-.3+.6*j/24.,-.54+.16*k/24.);p.emplace_back(first+depth,-.3+.6*j/24.,-.38+.15*k/24.);}return p;};
    const std::array<double,4> q{0,0,0,1};const Vec zero=Vec::Zero(),ground(0,0,-.54);const auto& detector=parameters.at("detector");double leaf=parameters.at("pointcloud").at("leaf_size");
    auto policy=scene(.1);std::vector<Line> lines{{Vec(.1,-.3,-.38),Vec(.1,.3,-.38)},{Vec(.4,-.3,-.23),Vec(.4,.3,-.23)}};
    const auto positive=geometry(policy,lines,zero,q,zero,detector,leaf,cfg,&ground,true,&broad);
    if(!positive.valid()||positive.selected.size()!=2)std::cerr<<positive.json().dump()<<"\n";
    check(positive.valid()&&positive.selected.size()==2,"same-frame rear support recovers close two-step geometry");
    check(std::abs(positive.physical[1]-.1)<1e-9&&std::abs(positive.physical[2]-.16)<1e-9&&std::abs(positive.physical[5]-.31)<1e-9,"root distance and adjacent rise chain");
    check(!geometry(policy,lines,zero,q,zero,detector,leaf,cfg,&ground,true).valid(),"policy-only missing floor remains unobservable");
    Points none;check(!geometry(none,lines,zero,q,zero,detector,leaf,cfg,&ground,true,&broad).valid(),"auxiliary floor alone cannot generate stairs");
    check(!geometry(policy,lines,zero,q,zero,detector,leaf,cfg,&ground,true,&none).valid(),"missing lower evidence cannot generate stairs");
    Points distant;for(auto p:broad){p.x()-=2;distant.push_back(p);}check(!geometry(policy,lines,zero,q,zero,detector,leaf,cfg,&ground,true,&distant).valid(),"remote disconnected support cannot bypass local before evidence");
    for(double depth:{.30,.35,.40,.45}){auto p=scene(.1,depth);std::vector<Line> edges{lines[0],{Vec(.1+depth,-.3,-.23),Vec(.1+depth,.3,-.23)}};
        const auto good=geometry(p,edges,zero,q,zero,detector,leaf,cfg,&ground,true,&broad);
        check(good.valid()&&good.physical[3]==1&&std::abs(good.physical[5]-.31)<1e-9,"continuous deep tread must preserve second step");}
    {auto p=scene(.1,.4);p.erase(std::remove_if(p.begin(),p.end(),[](const auto& v){return std::abs(v.z()+.38)<1e-9&&v.x()>.215&&v.x()<.275;}),p.end());
        const auto broken=geometry(p,{{Vec(.1,-.3,-.38),Vec(.1,.3,-.38)},{Vec(.5,-.3,-.23),Vec(.5,.3,-.23)}},zero,q,zero,detector,leaf,cfg,&ground,true,&broad);
        check(!broken.physical[3],"disconnected components inside local fit must not combine into B2");}
    // A current measured lateral path may leave the local fit corridor.
    // No support-only, off-plane or unobserved connection can repair a gap.
    {auto broken=scene(.1,.4);broken.erase(std::remove_if(broken.begin(),broken.end(),[](const auto& v){return std::abs(v.z()+.38)<1e-9&&v.x()>.215&&v.x()<.275;}),broken.end());
        Points path;for(int ix=0;ix<=16;++ix)for(int iy=0;iy<=9;++iy)path.emplace_back(.14+.32*ix/16.,.325+.225*iy/9.,-.38);
        const std::vector<Line> edges{{Vec(.1,-.3,-.38),Vec(.1,.3,-.38)},{Vec(.5,-.3,-.23),Vec(.5,.3,-.23)}};
        auto evaluate=[&](const Points& points,const Points& support){return geometry(points,edges,zero,q,zero,detector,leaf,cfg,&ground,true,&support);};
        auto connected=broken;connected.insert(connected.end(),path.begin(),path.end());const auto good=evaluate(connected,broad);
        check(good.physical[3]==1,"measured full-policy lateral path preserves second edge");
        check(std::abs(good.physical[2]-.16)<1e-9&&std::abs(good.physical[5]-.31)<1e-9,"lateral path does not alter signed rise");
        check(!evaluate(broken,broad).physical[3],"cropped-away path cannot be invented");
        auto full_gap=connected;full_gap.erase(std::remove_if(full_gap.begin(),full_gap.end(),[](const auto& v){return std::abs(v.z()+.38)<1e-9&&v.x()>.215&&v.x()<.275;}),full_gap.end());
        check(!evaluate(full_gap,broad).physical[3],"transverse gap across full policy remains rejected");
        auto wall=broken;for(auto v:path){v.z()+=.06;wall.push_back(v);}check(!evaluate(wall,broad).physical[3],"off-plane side wall cannot bridge tread");
        auto support=broad;support.insert(support.end(),path.begin(),path.end());check(!evaluate(broken,support).physical[3],"support-only returns cannot become tread topology");
    }
    Points one;for(auto p:policy)if(p.x()<.4-leaf)one.push_back(p);const auto single=geometry(one,lines,zero,q,zero,detector,leaf,cfg,&ground,true,&broad);
    check(single.valid()&&!single.physical[3],"missing second tread preserves single step");
    const auto& start=positive.selected.at(0).at("edge_start_world");const auto& end=positive.selected.at(0).at("edge_end_world");check(std::abs(start[0].get<double>()-.1)<1e-9&&std::abs(end[0].get<double>()-.1)<1e-9,"frontier intersection agrees with output D");
    RegistrationCore core;core.spatial.mode=SpatialMode::GravityAlignedFrontOriginals;core.spatial.offset.setZero();core.spatial.current_support=true;core.spatial.support_x_min=-1.9;core.spatial.support_x_max=1.9;core.spatial.support_half_width=.65;
    core.profile.quality_start=100;core.profile.minimum_points=12;core.profile.confidence_frames=1;core.state.quality_ok=true;
    Points original=broad;original.insert(original.end(),policy.begin(),policy.end());auto rc=std::make_shared<RegistrationCloud>();rc->stamp=10;rc->decode=[&]{return original;};core.add_cloud(rc);auto odom=std::make_shared<RegistrationOdom>();odom->stamp=10;core.add_odom(odom);
    const auto decision=core.forward(10,[]{return true;});const auto front=spatial_indices(original,zero,Eigen::Vector4d(0,0,0,1),core.spatial);std::vector<size_t> policy_indices;bool extra=false;
    for(size_t i=0;i<decision.indices.size();++i){if(decision.point_roles[i]&1)policy_indices.push_back(decision.indices[i]);if(decision.point_roles[i]==2)extra=true;}
    check(decision.code==RegistrationDecision::Publish&&extra&&policy_indices==front.indices,"actual registration core preserves policy and appends current support");
    std::cout<<Json({{"pass",true},{"checks",checks},{"motor_commands",0}}).dump()<<'\n';return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
