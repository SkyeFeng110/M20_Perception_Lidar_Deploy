#pragma once
// Guarded registration and original-point spatial selection. No ROS or motors.
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

namespace gos6d {
using Vec=Eigen::Vector3d;
using Points=std::vector<Vec>;
struct Key {
  std::int64_t x{},y{},z{};
  bool operator==(const Key& o)const{return x==o.x&&y==o.y&&z==o.z;}
};
struct KeyHash {
  std::size_t operator()(const Key& k)const noexcept {
    auto mix=[](std::uint64_t x){x+=0x9e3779b97f4a7c15ULL;x=(x^(x>>30))*0xbf58476d1ce4e5b9ULL;x=(x^(x>>27))*0x94d049bb133111ebULL;return x^(x>>31);};
    return mix(k.x)^(mix(k.y)<<1)^(mix(k.z)<<2);
  }
};
// Match NumPy float->signed integer conversion, including overflow sentinel.
inline std::int64_t cell_integer(double x,int bits) {
  const double lo=bits==32?double(INT32_MIN):-9223372036854775808.0;
  const double hi=bits==32?2147483648.0:9223372036854775808.0;
  if(!std::isfinite(x)||x<lo||x>=hi)return bits==32?INT32_MIN:INT64_MIN;
  return static_cast<std::int64_t>(x);
}
template<class Scalar> inline Key cell(const Vec& p,double leaf,int bits=32) {
  return {cell_integer(std::floor(Scalar(p.x())/Scalar(leaf)),bits),cell_integer(std::floor(Scalar(p.y())/Scalar(leaf)),bits),cell_integer(std::floor(Scalar(p.z())/Scalar(leaf)),bits)};
}
inline std::vector<std::uint8_t> key_bytes(const Key& k,int bits) {
  std::vector<std::uint8_t> b; b.reserve(3*bits/8);
  for(auto v:{k.x,k.y,k.z})for(int i=0;i<bits/8;++i)b.push_back(static_cast<std::uint64_t>(v)>>(8*i));
  return b;
}
inline std::vector<std::size_t> first_indices(const std::vector<Key>& keys,int bits=32,bool input_order=false) {
  std::unordered_map<Key,std::size_t,KeyHash> seen;
  std::vector<std::pair<std::vector<std::uint8_t>,std::size_t>> unique;
  for(std::size_t i=0;i<keys.size();++i)if(seen.emplace(keys[i],i).second)unique.push_back({key_bytes(keys[i],bits),i});
  std::sort(unique.begin(),unique.end(),[](const auto& a,const auto& b){return a.first<b.first;});
  std::vector<std::size_t> result;for(auto& v:unique)result.push_back(v.second);
  if(input_order)std::sort(result.begin(),result.end());return result;
}
struct DecisionResidualSample {Vec source=Vec::Zero(),nearest=Vec::Zero();double distance=0;bool found=false;};
struct ResidualOverlap {
  bool enabled=false;
  double minimum_fraction=.8,fraction=0;
  std::size_t minimum_matches=96,matches=0,total=0;
  bool sufficient=false;
};
struct ResidualScene { Points source_roi,reference; };
template<class Scalar=double> inline double residual_p95(const Points& source,const Points& target,double leaf=.2,int count=128,double quantile=.95,std::vector<DecisionResidualSample>* samples=nullptr,ResidualOverlap* overlap=nullptr) {
  if(samples)samples->clear();
  if(source.empty()||target.empty())return std::numeric_limits<double>::infinity();
  std::unordered_map<Key,std::vector<std::size_t>,KeyHash> grid;
  for(std::size_t i=0;i<target.size();++i)grid[cell<Scalar>(target[i],leaf)].push_back(i);
  const auto stride=std::max<std::size_t>(1,source.size()/count);
  std::vector<double> distances;
  for(std::size_t i=0;i<source.size()&&distances.size()<std::size_t(count);i+=stride){
    auto k=cell<Scalar>(source[i],leaf);Scalar best=std::numeric_limits<Scalar>::infinity();std::size_t nearest=0;bool found=false;
    for(int x=-1;x<=1;++x)for(int y=-1;y<=1;++y)for(int z=-1;z<=1;++z){
      auto it=grid.find({k.x+x,k.y+y,k.z+z});if(it==grid.end())continue;
      for(auto j:it->second){Scalar dx=Scalar(target[j].x())-Scalar(source[i].x()),dy=Scalar(target[j].y())-Scalar(source[i].y()),dz=Scalar(target[j].z())-Scalar(source[i].z());
        Scalar d=Scalar(Scalar(dx*dx+dy*dy)+dz*dz);if(d<best){best=d;nearest=j;found=true;}}
    }
    distances.push_back(std::sqrt(best));
    if(samples)samples->push_back({source[i],found?target[nearest]:Vec::Zero(),double(distances.back()),found});
  }
  if(overlap){
    overlap->total=distances.size();
    overlap->matches=std::count_if(distances.begin(),distances.end(),[](double d){return std::isfinite(d);});
    overlap->fraction=overlap->total?double(overlap->matches)/overlap->total:0.;
    overlap->sufficient=overlap->matches>=overlap->minimum_matches&&overlap->fraction>=overlap->minimum_fraction;
    if(overlap->enabled){
      // New field-of-view geometry has no correspondence in an old scan.
      // Require substantial overlap before measuring error on correspondences;
      // missing overlap itself remains a rejection, never an automatic reset.
      if(!overlap->sufficient)return std::numeric_limits<double>::infinity();
      distances.erase(std::remove_if(distances.begin(),distances.end(),[](double d){return !std::isfinite(d);}),distances.end());
    }
  }
  std::sort(distances.begin(),distances.end());return distances[std::size_t(quantile*(distances.size()-1))];
}
enum class SpatialMode {BodyVoxelSphere,GravityAlignedFrontOriginals};
inline SpatialMode parse_spatial_mode(const std::string& mode){
  if(mode=="body_voxel_sphere")return SpatialMode::BodyVoxelSphere;
  if(mode=="gravity_aligned_front_originals")return SpatialMode::GravityAlignedFrontOriginals;
  throw std::invalid_argument("unknown spatial prefilter mode");
}
inline const char* spatial_mode_name(SpatialMode mode){
  switch(mode){
    case SpatialMode::BodyVoxelSphere:return "body_voxel_sphere";
    case SpatialMode::GravityAlignedFrontOriginals:return "gravity_aligned_front_originals";
  }
  throw std::invalid_argument("invalid spatial prefilter mode");
}
struct SpatialProfile {
  bool enabled=true;SpatialMode mode=SpatialMode::BodyVoxelSphere;
  Vec center{.32028,0,-.013},offset{-.0632,.0268,.0435};double radius=3.,leaf=.02;
  double front_x_min=-.15,front_x_max=1.9,front_half_width=.65,imu_z_min=-2.5,imu_z_max=1.5;
  bool current_support=false;
  double support_x_min=0,support_x_max=0,support_half_width=0;
};
struct PrefilterResult {std::vector<std::size_t> indices;std::size_t radius_count=0;};
inline Eigen::Matrix3d normalized_rotation(const Eigen::Vector4d& q){
  if(!q.allFinite()||std::abs(q.norm()-1.)>.02)throw std::invalid_argument("invalid prefilter geometry");
  const Eigen::Vector4d a=q/q.norm();double x=a[0],y=a[1],z=a[2],w=a[3];Eigen::Matrix3d R;
  R<<1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y);return R;
}
inline PrefilterResult spatial_indices(const Points& points,const Vec& position,const Eigen::Vector4d& q,const SpatialProfile& p){
  if(!position.allFinite()||!p.offset.allFinite())throw std::invalid_argument("invalid prefilter geometry");
  const auto R=normalized_rotation(q);
  if(p.mode==SpatialMode::GravityAlignedFrontOriginals){
    for(double v:{p.front_x_min,p.front_x_max,p.front_half_width,p.imu_z_min,p.imu_z_max})if(!std::isfinite(v))throw std::invalid_argument("invalid front ROI geometry");
    if(p.front_x_min>=p.front_x_max||p.front_half_width<=0||p.imu_z_min>=p.imu_z_max)throw std::invalid_argument("invalid front ROI geometry");
    const double yaw=std::atan2(R(1,0),R(0,0)),c=std::cos(yaw),s=std::sin(yaw);
    const Vec base=position+R*p.offset;PrefilterResult r;r.indices.reserve(points.size());
    for(std::size_t i=0;i<points.size();++i){
      if(!points[i].allFinite())throw std::invalid_argument("invalid prefilter geometry");
      const Vec delta=points[i]-base;const double x=c*delta.x()+s*delta.y(),y=-s*delta.x()+c*delta.y(),z=points[i].z()-position.z();
      if(x>=p.front_x_min&&x<=p.front_x_max&&std::abs(y)<=p.front_half_width&&z>=p.imu_z_min&&z<=p.imu_z_max)r.indices.push_back(i);
    }
    r.radius_count=r.indices.size();return r;
  }
  if(p.mode!=SpatialMode::BodyVoxelSphere)throw std::invalid_argument("invalid spatial prefilter mode");
  if(!p.center.allFinite()||!std::isfinite(p.radius)||!std::isfinite(p.leaf)||p.radius<=0||p.leaf<=0)throw std::invalid_argument("invalid prefilter geometry");
  std::vector<std::size_t> inside;std::vector<Key> keys;
  for(std::size_t i=0;i<points.size();++i){if(!points[i].allFinite())throw std::invalid_argument("invalid prefilter geometry");Vec body=R.transpose()*(points[i]-position)-p.offset;Vec delta=body-p.center;
    if(delta.squaredNorm()<=p.radius*p.radius){inside.push_back(i);keys.push_back(cell<double>(body,p.leaf,64));}}
  PrefilterResult r;r.radius_count=inside.size();for(auto i:first_indices(keys,64,true))r.indices.push_back(inside[i]);return r;
}
struct RegistrationProfile {
  bool common_roi_quality=false;
  double minimum_common_roi_fraction=.8;
  bool overlap_aware_residual=false;
  double residual_min_overlap_fraction=.8;
  int residual_min_overlap_samples=96;
  double pose_recheck_m=.3,pose_recheck_deg=15.;
  double future_tolerance=.05,pose_norm_tolerance=.02,roi_xy_m=3.,roi_z_min=-2.,roi_z_max=1.5,residual_max=.15,reference_leaf=.05,residual_cell=.2,residual_quantile=.95,publish_period=.08,source_max_age=1.,max_pair_delta=.02;
  int minimum_points=128,quality_period=10,quality_start=20,reference_retention=50,residual_sample_count=128,confidence_frames=3,cloud_queue=20,odom_queue=40;
};
struct RegistrationStamp {std::int32_t sec{};std::uint32_t nanosec{};};
struct RegistrationCloud {double stamp{},receipt_mono=std::numeric_limits<double>::quiet_NaN();std::string frame="world";std::function<Points()> decode;std::shared_ptr<void> payload;std::optional<RegistrationStamp> source_stamp;};
struct RegistrationOdom {double stamp{};std::string frame="world";Vec position=Vec::Zero();Eigen::Vector4d q{0,0,0,1};std::shared_ptr<void> payload;double receipt_mono=std::numeric_limits<double>::quiet_NaN();std::optional<RegistrationStamp> source_stamp;};
struct CommonRoiComparison {Points points;double volume_fraction=0;};
inline CommonRoiComparison common_roi_comparison(const Points& roi,const Vec& current,const Vec& previous,const RegistrationProfile&p){
  if(!current.allFinite()||!previous.allFinite()||!std::isfinite(p.roi_xy_m)||p.roi_xy_m<=0||
     !std::isfinite(p.roi_z_min)||!std::isfinite(p.roi_z_max)||p.roi_z_min>=p.roi_z_max)
    throw std::invalid_argument("invalid common ROI geometry");
  CommonRoiComparison out;
  const double width=2.*p.roi_xy_m,height=p.roi_z_max-p.roi_z_min;
  out.volume_fraction=std::max(0.,width-std::abs(current.x()-previous.x()))*
    std::max(0.,width-std::abs(current.y()-previous.y()))*
    std::max(0.,height-std::abs(current.z()-previous.z()))/(width*width*height);
  out.points.reserve(roi.size());
  for(const auto&v:roi){
    const float dx=float(v.x())-float(previous.x()),dy=float(v.y())-float(previous.y()),dz=float(v.z())-float(previous.z());
    if(std::abs(dx)<p.roi_xy_m&&std::abs(dy)<p.roi_xy_m&&dz>p.roi_z_min&&dz<p.roi_z_max)out.points.push_back(v);
  }
  return out;
}
struct RegistrationState {
  bool has_reference_position=false;
  Vec reference_position=Vec::Zero();
  std::size_t quality_current_roi_points=0,quality_common_roi_points=0;
  double quality_common_roi_fraction=1.;
  Vec input_position=Vec::Zero();Eigen::Vector4d input_q{0,0,0,1};
  double input_pose_stamp=-1.;bool has_input_pose=false;
  std::uint64_t pose_rechecks=0;
  int matched=0,confidence=0,forwarded=0,scan_forwarded=0,prefilter_frames=0;
  std::size_t prefilter_input_total=0,prefilter_output_total=0,prefilter_radius_total=0;
  double last_stamp=-1.,last_publish=-1.;bool quality_ok=false;
  std::unordered_map<Key,std::pair<Vec,int>,KeyHash> reference;
  std::unordered_map<std::string,int> rejected;
  std::vector<double> quality_p95;std::size_t reference_voxels=0;bool reference_count_set=false;
  std::string blocked_reason,last_rejection;
  std::uint64_t quality_checks=0;double last_residual=std::numeric_limits<double>::quiet_NaN();
  std::vector<DecisionResidualSample> residual_samples;
  std::size_t quality_roi_points=0,quality_reference_points=0;
  int quality_reference_oldest=0,quality_reference_newest=0;
  ResidualOverlap overlap;
  std::shared_ptr<const ResidualScene> quality_scene;
};
struct RegistrationDecision {
  enum Code {Wait,Reject,Matched,Publish} code=Wait;std::string reason;
  std::shared_ptr<RegistrationCloud> cloud;std::shared_ptr<RegistrationOdom> odom;
  Points points;std::vector<std::size_t> indices;
  std::vector<std::uint8_t> point_roles;
};
class RegistrationCore {
 public:
  RegistrationProfile profile;SpatialProfile spatial;RegistrationState state;
  bool latest_paired=false;
  std::uint64_t dropped_stale=0,dropped_superseded=0;
  double selected_pair_delta=std::numeric_limits<double>::quiet_NaN();
  std::shared_ptr<RegistrationCloud> selected_cloud;
  std::shared_ptr<RegistrationOdom> selected_odom;
  std::deque<std::shared_ptr<RegistrationCloud>> clouds;std::deque<std::shared_ptr<RegistrationOdom>> odoms;
  void add_cloud(std::shared_ptr<RegistrationCloud> c){if(clouds.size()>=std::size_t(profile.cloud_queue))clouds.pop_front();clouds.push_back(c);}
  void add_odom(std::shared_ptr<RegistrationOdom> o){if(odoms.size()>=std::size_t(profile.odom_queue))odoms.pop_front();odoms.push_back(o);}
  RegistrationDecision reject(std::string why){state.last_rejection=why;++state.rejected[why];state.confidence=0;RegistrationDecision d;d.code=RegistrationDecision::Reject;d.reason=why;return d;}
  void latch_block(){if(!state.blocked_reason.empty())return;state.blocked_reason=state.last_rejection.empty()?"input_unavailable":state.last_rejection;state.confidence=0;state.quality_ok=false;clouds.clear();}
  RegistrationDecision forward(double now,const std::function<bool()>& identity_ok){
    auto& s=state;const auto& p=profile;
    selected_cloud.reset();selected_odom.reset();selected_pair_delta=std::numeric_limits<double>::quiet_NaN();
    if(!s.blocked_reason.empty()){clouds.clear();return {};}
    if(clouds.empty())return {};
    if(latest_paired){
      // Queue housekeeping is not a geometry rejection and does not reset quality.
      for(auto it=clouds.begin();it!=clouds.end();){
        if(now-(*it)->stamp>p.source_max_age){it=clouds.erase(it);++dropped_stale;}
        else if((*it)->stamp<=s.last_stamp){it=clouds.erase(it);++dropped_superseded;}
        else ++it;
      }
      if(clouds.empty()||odoms.empty())return {};
      std::shared_ptr<RegistrationCloud> newest;
      for(const auto& candidate:clouds){
        if(now-candidate->stamp< -p.future_tolerance)continue;
        const bool paired=std::any_of(odoms.begin(),odoms.end(),[&](const auto&o){return std::abs(o->stamp-candidate->stamp)<=p.max_pair_delta;});
        if(paired&&(!newest||candidate->stamp>newest->stamp))newest=candidate;
      }
      if(!newest)return {};
      for(auto it=clouds.begin();it!=clouds.end();){if(*it!=newest&&(*it)->stamp<=newest->stamp){it=clouds.erase(it);++dropped_superseded;}else ++it;}
      auto it=std::find(clouds.begin(),clouds.end(),newest);std::rotate(clouds.begin(),it,it+1);
    }
    auto c=clouds.front();double age=now-c->stamp;
    selected_cloud=c;
    if(odoms.empty()){if(age>1.){clouds.pop_front();return reject("no_odom");}return {};}
    auto o=*std::min_element(odoms.begin(),odoms.end(),[&](const auto&a,const auto&b){return std::abs(a->stamp-c->stamp)<std::abs(b->stamp-c->stamp);});
    double delta=std::abs(o->stamp-c->stamp);
    selected_pair_delta=delta;selected_odom=o;
    if(age< -p.future_tolerance)return {};
    if(delta>p.max_pair_delta){if(age>p.source_max_age){clouds.pop_front();return reject("unmatched_or_stale");}return {};}
    clouds.pop_front();if(c->frame!="world"||o->frame!="world")return reject("frame");
    if(age< -p.future_tolerance||age>p.source_max_age)return reject("stale");
    if(c->stamp<=s.last_stamp)return reject("nonmonotonic");
    if(!identity_ok())return reject("publisher_identity");
    if(!o->position.allFinite()||!o->q.allFinite()||std::abs(o->q.norm()-1.)>p.pose_norm_tolerance)return reject("invalid_pose");
    Points points;try{points=c->decode();}catch(const std::exception&){return reject("cloud_layout");}
    Points roi;for(const auto& x:points){if(!x.allFinite())return reject("nonfinite_cloud");
      // Cloud XYZ is FLOAT32. NumPy performs these scalar operations in that dtype.
      float dx=float(x.x())-float(o->position.x()),dy=float(x.y())-float(o->position.y()),dz=float(x.z())-float(o->position.z());
      if(std::abs(dx)<p.roi_xy_m&&std::abs(dy)<p.roi_xy_m&&dz>p.roi_z_min&&dz<p.roi_z_max)roi.push_back(x);}
    if(roi.size()<std::size_t(p.minimum_points))return reject("empty_roi");
    const Eigen::Vector4d input_q=o->q.normalized();
    bool pose_recheck=false;
    if(s.has_input_pose){
      const double angle=2.*std::acos(std::clamp(std::abs(input_q.dot(s.input_q)),0.,1.))*180./std::acos(-1.);
      pose_recheck=(o->position-s.input_position).norm()>p.pose_recheck_m||angle>p.pose_recheck_deg||c->stamp<=s.input_pose_stamp;
    }
    if(!s.has_input_pose||c->stamp>s.input_pose_stamp){
      s.input_position=o->position;s.input_q=input_q;s.input_pose_stamp=c->stamp;s.has_input_pose=true;
    }
    ++s.matched;
    if(s.matched>=p.quality_start&&(pose_recheck||!s.quality_ok||s.matched%p.quality_period==0)){
      if(pose_recheck)++s.pose_rechecks;
      const bool recovering=!s.quality_ok&&s.matched>p.quality_start;
      if(!recovering)for(auto it=s.reference.begin();it!=s.reference.end();)if(s.matched-it->second.second>=p.reference_retention)it=s.reference.erase(it);else ++it;
      Points target;s.quality_reference_oldest=s.matched;s.quality_reference_newest=0;
      for(auto& v:s.reference){target.push_back(v.second.first);s.quality_reference_oldest=std::min(s.quality_reference_oldest,v.second.second);s.quality_reference_newest=std::max(s.quality_reference_newest,v.second.second);}
      Points comparison=roi;s.quality_current_roi_points=roi.size();s.quality_common_roi_fraction=1.;
      if(p.common_roi_quality&&s.has_reference_position){
        auto common=common_roi_comparison(roi,o->position,s.reference_position,p);
        comparison=std::move(common.points);s.quality_common_roi_fraction=common.volume_fraction;
      }
      s.quality_common_roi_points=comparison.size();
      if(p.common_roi_quality&&(s.quality_common_roi_fraction<p.minimum_common_roi_fraction||comparison.size()<std::size_t(p.residual_sample_count))){
        s.quality_ok=false;return reject("registration_common_roi_insufficient");
      }
      s.quality_roi_points=comparison.size();s.quality_reference_points=target.size();
      s.overlap=ResidualOverlap{};s.overlap.enabled=p.overlap_aware_residual;
      s.overlap.minimum_fraction=p.residual_min_overlap_fraction;s.overlap.minimum_matches=p.residual_min_overlap_samples;
      double d=residual_p95<float>(comparison,target,p.residual_cell,p.residual_sample_count,p.residual_quantile,&s.residual_samples,&s.overlap);
      ++s.quality_checks;s.last_residual=d;s.quality_p95.push_back(d);if(s.quality_p95.size()>600)s.quality_p95.erase(s.quality_p95.begin());
      s.quality_ok=d<=p.residual_max;
      if(!s.quality_ok){
        if(!recovering)s.quality_scene=std::make_shared<ResidualScene>(ResidualScene{std::move(comparison),std::move(target)});
        return reject(p.overlap_aware_residual&&!s.overlap.sufficient?"registration_overlap":"registration_residual");
      }
      if(recovering)for(auto it=s.reference.begin();it!=s.reference.end();)if(s.matched-it->second.second>=p.reference_retention)it=s.reference.erase(it);else ++it;
    }
    if(s.matched<p.quality_start||s.quality_ok){std::vector<Key> keys;for(auto& x:roi)keys.push_back(cell<float>(x,p.reference_leaf));for(auto i:first_indices(keys))s.reference[keys[i]]={roi[i],s.matched};s.reference_position=o->position;s.has_reference_position=true;}
    s.reference_voxels=s.reference.size();s.reference_count_set=true;s.last_stamp=c->stamp;++s.confidence;
    RegistrationDecision d;d.code=RegistrationDecision::Matched;d.reason="warmup";
    if(s.confidence<p.confidence_frames||!s.quality_ok)return d;
    if(c->stamp-s.last_publish<p.publish_period){d.reason="publish_period";return d;}
    s.last_publish=c->stamp;
    if(spatial.enabled){auto selected=spatial_indices(points,o->position,o->q,spatial);d.indices=selected.indices;if(d.indices.size()<std::size_t(p.minimum_points))return reject("prefilter_empty");++s.prefilter_frames;s.prefilter_input_total+=points.size();s.prefilter_output_total+=d.indices.size();s.prefilter_radius_total+=selected.radius_count;}
    else{d.indices.resize(points.size());std::iota(d.indices.begin(),d.indices.end(),0);}
    if(spatial.current_support){
      if(spatial.mode!=SpatialMode::GravityAlignedFrontOriginals||!spatial.enabled||
         !std::isfinite(spatial.support_x_min)||!std::isfinite(spatial.support_x_max)||!std::isfinite(spatial.support_half_width)||
         spatial.support_x_min>=spatial.support_x_max||spatial.support_half_width<=0)throw std::invalid_argument("invalid current support ROI");
      const auto R=normalized_rotation(o->q);const Vec base=o->position+R*spatial.offset;
      const double yaw=std::atan2(R(1,0),R(0,0)),cs=std::cos(yaw),sn=std::sin(yaw);
      std::vector<std::uint8_t> roles(points.size(),0);for(auto i:d.indices)roles.at(i)=1;
      for(std::size_t i=0;i<points.size();++i){const Vec v=points[i]-base;
        const double x=cs*v.x()+sn*v.y(),y=-sn*v.x()+cs*v.y(),z=points[i].z()-o->position.z();
        if(x>=spatial.support_x_min&&x<=spatial.support_x_max&&std::abs(y)<=spatial.support_half_width&&z>=spatial.imu_z_min&&z<0)roles[i]|=2;
      }
      d.indices.clear();for(std::size_t i=0;i<roles.size();++i)if(roles[i]){d.indices.push_back(i);d.point_roles.push_back(roles[i]);}
    }
    d.code=RegistrationDecision::Publish;d.reason="ok";d.cloud=c;d.odom=o;d.points=std::move(points);++s.forwarded;++s.scan_forwarded;return d;
  }
};
}
