#pragma once
#include <Eigen/Dense>
#include <array>
#include <vector>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <limits>
#include <set>
#include <map>
#include "json.hpp"
namespace gos6d {
using Json=nlohmann::json;
using Vec=Eigen::Vector3d;
using Points=std::vector<Vec>;
using Features=std::array<double,6>;
struct Line {Vec start,end;bool remembered=false;double measured_stamp=0;};
struct GeometryConfig {
    bool current_support_geometry=false;
    double window,gap,half_width,x_span,y_span,residual,max_slope,face_fraction;
    double face_z_slope,face_y_difference,min_denominator;
    size_t minimum_points;
    explicit GeometryConfig(const Json& c):window(c.at("support_window_m")),gap(c.at("support_gap_m")),
    half_width(c.at("half_width_m")),x_span(c.at("minimum_x_span_m")),y_span(c.at("minimum_y_span_m")),
    residual(c.at("plane_residual_m")),max_slope(c.at("maximum_tread_slope")),face_fraction(c.at("minimum_face_height_fraction")),
    face_z_slope(c.at("maximum_face_z_slope")),face_y_difference(c.at("maximum_face_y_slope_difference")),
    min_denominator(c.at("minimum_intersection_denominator")),minimum_points(c.at("minimum_points")) {
        current_support_geometry=c.value("current_support_geometry",false);
        for(double v:{window,gap,half_width,x_span,y_span,residual,max_slope,face_fraction,face_z_slope,face_y_difference,min_denominator})
            if(!std::isfinite(v)||v<=0)throw std::invalid_argument("invalid geometry profile");
        if(minimum_points<3||window<=gap)throw std::invalid_argument("invalid geometry support");
    }
};
struct Fit {Vec coefficients=Vec::Zero();Points points;bool valid=false;};
inline Vec solve(const Points& points,int target) {
    Eigen::MatrixXd X(points.size(),3);Eigen::VectorXd y(points.size());
    const int a=target==2?0:1,b=target==2?1:2;
    for(size_t i=0;i<points.size();++i){X.row(i)<<points[i][a],points[i][b],1.;y[i]=points[i][target];}
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(X,Eigen::ComputeThinU|Eigen::ComputeThinV);
    svd.setThreshold(std::numeric_limits<double>::epsilon()*std::max<size_t>(points.size(),3));
    return svd.solve(y);
}
inline Fit fit(const Points& points,int target,const GeometryConfig& cfg) {
    Fit out;if(points.size()<cfg.minimum_points)return out;
    Points kept=points;const int a=target==2?0:1,b=target==2?1:2;
    for(int iteration=0;iteration<3;++iteration){
        if(kept.size()<cfg.minimum_points)return out;
        const Vec c=solve(kept,target);if(!c.allFinite())return out;
        kept.clear();
        for(const Vec& p:points)if(std::abs(p[target]-c[0]*p[a]-c[1]*p[b]-c[2])<=cfg.residual)kept.push_back(p);
    }
    if(kept.size()<cfg.minimum_points)return out;
    out.coefficients=solve(kept,target);out.points=std::move(kept);out.valid=out.coefficients.allFinite();return out;
}
inline double span(const Points& p,int axis){
    double low=std::numeric_limits<double>::infinity(),high=-low;
    for(const auto& v:p){low=std::min(low,v[axis]);high=std::max(high,v[axis]);}
    return p.empty()?0.:high-low;
}
struct PlaneSupportQuality {
    bool valid=false;size_t independent_cells=0;double minor_span=0,query_bound=std::numeric_limits<double>::infinity();
    Json json()const{return {{"valid",valid},{"independent_cells",independent_cells},{"minor_span_m",minor_span},
        {"prediction_noise_bound_m",std::isfinite(query_bound)?Json(query_bound):Json()}};}
};
// Independent XY cells, rather than duplicate returns, determine conditioning.
// The existing plane residual supplies the noise scale and the admissible bound.
inline PlaneSupportQuality plane_support_quality(const Fit& f,const GeometryConfig& cfg,const Eigen::Vector2d& query){
    PlaneSupportQuality out;if(!f.valid||!query.allFinite())return out;
    std::set<std::array<long long,2>> seen;std::vector<Eigen::Vector2d> xy;
    for(const auto& p:f.points){const Eigen::Vector2d cell=p.head<2>()/cfg.residual;
        if(!cell.allFinite()||cell.cwiseAbs().maxCoeff()>double(INT32_MAX))return out;
        const std::array<long long,2> key{std::llround(std::floor(cell.x())),std::llround(std::floor(cell.y()))};
        if(seen.insert(key).second)xy.push_back(p.head<2>());
    }
    out.independent_cells=xy.size();if(xy.size()<cfg.minimum_points)return out;
    Eigen::Vector2d mean=Eigen::Vector2d::Zero();for(const auto& p:xy)mean+=p;mean/=xy.size();
    Eigen::Matrix2d scatter=Eigen::Matrix2d::Zero();for(const auto& p:xy){const Eigen::Vector2d d=p-mean;scatter+=d*d.transpose();}
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(scatter);if(eig.info()!=Eigen::Success)return out;
    const double low=eig.eigenvalues()[0],high=eig.eigenvalues()[1];
    if(!(high>0&&low>high*std::numeric_limits<double>::epsilon()*xy.size()))return out;
    out.minor_span=std::sqrt(12*low/xy.size());if(out.minor_span<cfg.x_span)return out;
    const Eigen::Vector2d delta=query-mean;const double leverage=1./xy.size()+delta.dot(scatter.ldlt().solve(delta));
    if(!std::isfinite(leverage)||leverage<0)return out;
    out.query_bound=cfg.residual*std::sqrt(leverage);out.valid=out.query_bound<=cfg.residual;return out;
}
// Build topology from all current policy returns; cropping to the local fit
// corridor here can cut an observed lateral connection. Fit seeds, centre
// bracketing and edge proximity still use the original local corridor.
// Current occupied XY cells connected to the actually fitted tread members.
// No centroid, height interpolation or historical point enters this set.
inline Points connected_tread_members(const Points& points,const Fit& tread,double edge_x,double edge_slope,double leaf,const GeometryConfig& cfg){
    using Cell=std::array<long long,2>;std::map<Cell,std::vector<size_t>> cells;
    auto key=[&](const Vec& p){const Eigen::Vector2d xy=p.head<2>()/leaf;
        if(!xy.allFinite()||xy.cwiseAbs().maxCoeff()>double(INT32_MAX))throw std::invalid_argument("tread grid range");
        return Cell{std::llround(xy.x()),std::llround(xy.y())};};
    for(size_t i=0;i<points.size();++i){const auto& p=points[i];if(p.x()-edge_x-edge_slope*p.y()<cfg.gap||
        std::abs(p.z()-tread.coefficients.x()*p.x()-tread.coefficients.y()*p.y()-tread.coefficients.z())>cfg.residual)continue;
        cells[key(p)].push_back(i);}
    std::set<Cell> seeds,seen;for(const auto& p:tread.points)seeds.insert(key(p));Points out;bool found=false;
    for(const auto& item:cells){if(!seen.insert(item.first).second)continue;
        std::vector<Cell> queue{item.first};Points component;bool seeded=false;double min_y=std::numeric_limits<double>::infinity(),max_y=-min_y,near=min_y;
        for(size_t head=0;head<queue.size();++head){const auto k=queue[head];seeded=seeded||seeds.count(k);
            for(auto i:cells.at(k)){const auto& p=points[i];component.push_back(p);if(std::abs(p.y())<=cfg.half_width){min_y=std::min(min_y,p.y());max_y=std::max(max_y,p.y());near=std::min(near,p.x()-edge_x-edge_slope*p.y());}}
            for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y){Cell n{k[0]+x,k[1]+y};if(cells.count(n)&&seen.insert(n).second)queue.push_back(n);}}
        if(seeded&&min_y<=0&&max_y>=0&&near<=cfg.gap+leaf){if(found)return {};found=true;out=std::move(component);}
    }
    return out;
}
inline Json point_json(const Vec& p){return Json::array({p.x(),p.y(),p.z()});}
inline Eigen::Matrix3d rotation(const std::array<double,4>& q){
    double sum=0;for(double v:q){if(!std::isfinite(v))throw std::invalid_argument("orientation");sum+=v*v;}
    if(std::abs(sum-1.)>.04)throw std::invalid_argument("orientation norm");
    // Preserve Python's unnormalised, tolerance-checked rotation formula.
    const double x=q[0],y=q[1],z=q[2],w=q[3];Eigen::Matrix3d R;
    R<<1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),
       2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),
       2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y);return R;
}
struct Result {
    Features physical{};Json selected=Json::array(),diagnostics=Json::array();
    std::string reason="ground_or_native_line_unavailable";Vec ground=Vec::Zero();size_t ground_support=0;
    bool processing_ok=false;
    bool valid()const{return physical[0]!=0;}
    std::string evidence_status()const{
        if(valid())return "measured_stairs";
        if(reason=="no_native_edge")return "no_edge_observed";
        if(reason.find("anchor_")==0||reason.find("approach_ground")==0||reason.find("ground_support")==0||reason=="no_measurable_edge_ground_unavailable")return "unobserved_current_support";
        return "unobserved_edge_evidence";
    }
    Json json()const{return {{"contract","stairdetector_measured_bdh_v1"},{"layout","B1,D1,H1,B2,D2,H2"},
        {"features",physical},{"selected",selected},{"candidate_diagnostics",diagnostics},{"reason",reason},
        {"source_valid",valid()},{"processing_ok",processing_ok},{"valid",false},{"policy_input",false},
        {"ground_fit_coefficients",point_json(ground)},{"ground_support_points",ground_support},{"evidence_status",evidence_status()}};}
};
inline Result geometry(const Points& body_points,const std::vector<Line>& world_lines,
                       const Vec& position,const std::array<double,4>& q,const Vec& offset,
                       const Json& detector,double leaf,const GeometryConfig& cfg,
                       const Vec* measured_ground_imu_yaw=nullptr,bool capture_tread_plane=false,
                       const Points* current_support_body=nullptr,const Points* verified_ground_imu_yaw=nullptr) {
    Result out;const auto R=rotation(q);const Vec base=position+R*offset;
    if(!position.allFinite()||!offset.allFinite())throw std::invalid_argument("pose");
    const double yaw=std::atan2(R(1,0),R(0,0));Eigen::Matrix3d Z=Eigen::AngleAxisd(yaw,Vec::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d A=Z.transpose()*R;
    Points points;points.reserve(body_points.size());
    for(const Vec& p:body_points){if(!p.allFinite())throw std::invalid_argument("cloud nonfinite");points.push_back(A*p);}
    Points support_points;
    if(current_support_body){for(const auto& p:*current_support_body){if(!p.allFinite())throw std::invalid_argument("support nonfinite");support_points.push_back(A*p);}}
    const Points& floor_points=current_support_body?support_points:points;
    if(points.size()<cfg.minimum_points){out.reason="insufficient_cloud_payload";return out;}
    struct Candidate{double x;size_t index;Vec point;double slope;};std::vector<Candidate> candidates;
    double nearest=std::numeric_limits<double>::infinity();
    for(size_t i=0;i<world_lines.size();++i){
        const Vec a=Z.transpose()*(world_lines[i].start-base),b=Z.transpose()*(world_lines[i].end-base);
        if(!a.allFinite()||!b.allFinite())throw std::invalid_argument("line nonfinite");
        if(a.y()*b.y()>0||std::abs(b.y()-a.y())<1e-8)continue;
        const Vec p=a-a.y()/(b.y()-a.y())*(b-a);if(p.x()<=0)continue;
        nearest=std::min(nearest,p.x());candidates.push_back({p.x(),i,p,(b.x()-a.x())/(b.y()-a.y())});
    }
    // A completed scan with no measured edge is a usable zero observation.
    // Ground support is needed to measure a nonzero height, not to admit zero.
    out.processing_ok=true;
    if(candidates.empty()){out.reason="no_native_edge";return out;}
    const Vec lever=A*offset;
    Vec reference_plane(0,0,-detector.at("robot_height").get<double>()-lever.z());
    if(measured_ground_imu_yaw){
        if(!measured_ground_imu_yaw->allFinite())throw std::invalid_argument("ground nonfinite");
        reference_plane=*measured_ground_imu_yaw;
        reference_plane.z()+=reference_plane.x()*lever.x()+reference_plane.y()*lever.y()-lever.z();
    }
    const double band=cfg.current_support_geometry?cfg.residual:detector.at("ground_height_buffer").get<double>()+leaf;
    Points floor;
    // A raw line has not earned the right to remove another edge's support.
    // Current-support mode uses the admitted current plane's actual inliers;
    // callers without that set fit the same current plane independently of lines.
    Points verified;
    if(verified_ground_imu_yaw){
        if(!cfg.current_support_geometry||!measured_ground_imu_yaw)throw std::invalid_argument("verified ground requires current plane");
        for(const auto& p:*verified_ground_imu_yaw){if(!p.allFinite())throw std::invalid_argument("verified ground nonfinite");verified.push_back(p-lever);}
    }
    const Points& ground_points=verified_ground_imu_yaw?verified:floor_points;
    for(const Vec& p:ground_points)if((cfg.current_support_geometry||current_support_body||p.x()>0)&&
        (cfg.current_support_geometry||p.x()<nearest-cfg.gap)&&std::abs(p.y())<=cfg.half_width&&
        std::abs(p.z()-reference_plane.x()*p.x()-reference_plane.y()*p.y()-reference_plane.z())<=band)floor.push_back(p);
    Fit ground;
    if(verified_ground_imu_yaw){ground.coefficients=reference_plane;ground.points=floor;ground.valid=floor.size()>=cfg.minimum_points;}
    else ground=fit(floor,2,cfg);
    if(!ground.valid){out.reason="no_measurable_edge_ground_unavailable";return out;}
    if(ground.coefficients.head<2>().norm()>cfg.max_slope||span(ground.points,0)<cfg.x_span||span(ground.points,1)<cfg.y_span){out.reason="ground_support_geometry";return out;}
    if(cfg.current_support_geometry){const auto quality=plane_support_quality(ground,cfg,Eigen::Vector2d::Zero());
        out.diagnostics.push_back({{"ground_support_quality",quality.json()}});if(!quality.valid){out.reason="ground_support_conditioning";return out;}}
    out.ground=ground.coefficients;out.ground_support=ground.points.size();
    out.processing_ok=true;
    if(candidates.empty()){out.reason="no_native_edge_with_ground_support";return out;}
    Vec current_ground=out.ground;Points previous_tread;double cumulative_height=0.;double last_x=-std::numeric_limits<double>::infinity();
    std::stable_sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){return a.x<b.x||(a.x==b.x&&a.index<b.index);});
    out.reason="no_ground_connected_native_edge";
    auto reject=[&](size_t index,const std::string& why){out.diagnostics.push_back({{"candidate",index},{"rejected",why}});};
    for(const auto& c:candidates){
        if(c.x<=last_x+leaf)continue;
        Points before,after;
        const Points& lower_points=cfg.current_support_geometry?(out.selected.empty()?ground.points:previous_tread):points;
        out.diagnostics.push_back({{"candidate",c.index},{"D",c.x},{"proposal_from_memory",world_lines[c.index].remembered},
            {"proposal_measured_stamp_s",world_lines[c.index].measured_stamp}});
        for(const Vec& p:lower_points){
            if(std::abs(p.y())>cfg.half_width)continue;const double signed_x=p.x()-(c.x+c.slope*p.y());
            if(signed_x>=-cfg.window&&signed_x<=-cfg.gap&&std::abs(p.z()-(current_ground[0]*p.x()+current_ground[1]*p.y()+current_ground[2]))<=cfg.residual)before.push_back(p);
        }
        for(const Vec& p:points){
            if(std::abs(p.y())>cfg.half_width)continue;
            const double signed_x=p.x()-(c.x+c.slope*p.y());
            if(signed_x>=cfg.gap&&signed_x<=cfg.window&&std::abs(p.z()-c.point.z())<=2*leaf)after.push_back(p);
        }
        out.diagnostics.back()["before_points"]=before.size();out.diagnostics.back()["before_x_span_m"]=span(before,0);
        out.diagnostics.back()["before_y_span_m"]=span(before,1);out.diagnostics.back()["after_seed_points"]=after.size();
        if(before.size()<cfg.minimum_points||span(before,0)<cfg.x_span||span(before,1)<cfg.y_span){reject(c.index,"before_support");continue;}
        if(cfg.current_support_geometry){Fit lower;lower.valid=true;lower.points=before;lower.coefficients=current_ground;
            if(!plane_support_quality(lower,cfg,Eigen::Vector2d(c.x,0)).valid){reject(c.index,"before_support_conditioning");continue;}}
        auto tread=fit(after,2,cfg);if(!tread.valid){reject(c.index,"after_support");continue;}
        if(cfg.current_support_geometry){const auto members=connected_tread_members(points,tread,c.x,c.slope,leaf,cfg);Points local;
            for(const auto& p:members)if(std::abs(p.y())<=cfg.half_width&&p.x()-c.x-c.slope*p.y()<=cfg.window)local.push_back(p);
            tread=fit(local,2,cfg);if(!tread.valid){reject(c.index,"tread_connectivity");continue;}}
        if(tread.coefficients.head<2>().norm()>cfg.max_slope||span(tread.points,0)<cfg.x_span||span(tread.points,1)<cfg.y_span){reject(c.index,"tread_geometry");continue;}
        if(cfg.current_support_geometry&&!plane_support_quality(tread,cfg,Eigen::Vector2d(c.x,0)).valid){reject(c.index,"tread_conditioning");continue;}
        const double lower=current_ground[0]*c.x+current_ground[2],upper=tread.coefficients[0]*c.x+tread.coefficients[2];
        const double rise=upper-lower;
        if(rise<detector.at("min_stair_height").get<double>()||rise>detector.at("max_stair_height").get<double>()){reject(c.index,"not_ascending_jump");continue;}
        Points near;
        for(const Vec& p:points)if(std::abs(p.y())<=cfg.half_width&&std::abs(p.x()-(c.x+c.slope*p.y()))<=2*leaf&&p.z()>lower+leaf/2&&p.z()<upper-leaf/2)near.push_back(p);
        auto face=fit(near,0,cfg);if(!face.valid){reject(c.index,"face_support");continue;}
        if(span(face.points,1)<cfg.y_span||span(face.points,2)<(upper-lower)*cfg.face_fraction||std::abs(face.coefficients[1])>cfg.face_z_slope||std::abs(face.coefficients[0]-c.slope)>cfg.face_y_difference){reject(c.index,"face_geometry");continue;}
        const double denominator=1-face.coefficients[1]*tread.coefficients[0];if(std::abs(denominator)<cfg.min_denominator){reject(c.index,"intersection_denominator");continue;}
        const double x=(face.coefficients[1]*tread.coefficients[2]+face.coefficients[2])/denominator,z=tread.coefficients[0]*x+tread.coefficients[2];
        if(std::abs(x-c.x)>3*leaf){reject(c.index,"intersection_candidate_distance");continue;}
        const Vec world=base+Z*Vec(x,0,z),body=R.transpose()*(world-base);
        // Training _elevation_points_yaw uses root-relative horizontal yaw x,
        // not the pitch/roll-dependent full body x. H2-H1 must remain the
        // second local jump even when the previous tread has a slope.
        const double local_rise=z-(current_ground[0]*x+current_ground[2]);
        const double height=cumulative_height+local_rise;
        const size_t slot=out.selected.size();out.physical[slot*3]=1.;out.physical[slot*3+1]=x;out.physical[slot*3+2]=height;
        out.selected.push_back({{"candidate_index",c.index},{"D",x},{"full_body_x_diagnostic",body.x()},{"H",height},{"rise",local_rise},{"point_world",point_json(world)},
             {"before_points",before.size()},{"tread_points",tread.points.size()},{"face_points",face.points.size()},
             {"proposal_from_memory",world_lines[c.index].remembered},{"proposal_measured_stamp_s",world_lines[c.index].measured_stamp}});
        if(capture_tread_plane){const Vec slope=Z*Vec(tread.coefficients.x(),tread.coefficients.y(),0);
            out.selected.back()["tread_plane_world"]=point_json(Vec(slope.x(),slope.y(),base.z()+tread.coefficients.z()-slope.x()*base.x()-slope.y()*base.y()));
            double lo=std::numeric_limits<double>::infinity(),hi=-lo;for(const auto& p:face.points){lo=std::min(lo,p.y());hi=std::max(hi,p.y());}
            auto edge=[&](double y){const double xx=(face.coefficients[0]*y+face.coefficients[1]*(tread.coefficients[1]*y+tread.coefficients[2])+face.coefficients[2])/denominator;
                return Vec(base+Z*Vec(xx,y,tread.coefficients[0]*xx+tread.coefficients[1]*y+tread.coefficients[2]));};
            out.selected.back()["edge_start_world"]=point_json(edge(lo));out.selected.back()["edge_end_world"]=point_json(edge(hi));}
        if(cfg.current_support_geometry)previous_tread=connected_tread_members(points,tread,c.x,c.slope,leaf,cfg);
        cumulative_height=height;last_x=x;current_ground=tread.coefficients;if(out.selected.size()==2)break;
    }
    if(out.valid())out.reason="ground_connected_native_edges_preview";return out;
}
inline Features actor(const Features& f,const Json& limits){
    Features result{};
    for(double x:f)if(!std::isfinite(x))throw std::invalid_argument("nonfinite physical feature");
    for(int i:{0,3})if((f[i]!=0&&f[i]!=1)||(f[i]==0&&(f[i+1]!=0||f[i+2]!=0)))throw std::invalid_argument("mask");
    if(f[3]&&!f[0])throw std::invalid_argument("second without first");
    auto rise_ok=[&](double h){return h>=limits.at("minimum_rise_m").get<double>()&&h<=limits.at("maximum_rise_m").get<double>();};
    if(f[0]){
        if(!rise_ok(f[2])||f[1]<limits.at("minimum_distance_m").get<double>()||f[1]>limits.at("maximum_first_distance_m").get<double>())throw std::invalid_argument("first actor range");
        result={1.,f[2],f[1],0.,0.,0.};
    }
    if(f[3]){
        const double h=f[5]-f[2];if(!rise_ok(h)||f[4]<=f[1]+limits.at("minimum_separation_m").get<double>())throw std::invalid_argument("second actor range");
        result[3]=1;result[4]=h;result[5]=f[4];
    }
    return result;
}
struct ActorCandidate {Features features{};std::string rejection;};
inline ActorCandidate actor_or_zero(const Features& physical,const Json& limits){
    try{return {actor(physical,limits),{}};}
    catch(const std::invalid_argument& e){
        const std::string reason=e.what();
        if(reason=="second actor range"){
            auto primary_only=physical;primary_only[3]=primary_only[4]=primary_only[5]=0.;
            return {actor(primary_only,limits),reason};
        }
        if(reason!="first actor range")throw;
        return {{},reason};
    }
}
} // namespace gos6d
