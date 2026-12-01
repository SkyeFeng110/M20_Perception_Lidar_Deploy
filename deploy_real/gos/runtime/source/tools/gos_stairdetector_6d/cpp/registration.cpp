#include "registration_core.hpp"
#include "current_cloud.hpp"
#include "timing_trace.hpp"
#include "registration_timing.hpp"
#include "registration_liveness.hpp"
#include "registration_residual_trace.hpp"
#include "registration_evidence.hpp"
#include "source_identity.hpp"
#include "json.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <staircase_msgs/msg/registered_scan.hpp>
#include <atomic>
#include <csignal>
#include <fstream>
#include <iostream>
#include <thread>
#include <unistd.h>
using Json=nlohmann::json;
using Cloud=sensor_msgs::msg::PointCloud2;
using Odom=nav_msgs::msg::Odometry;
using Clock=std::chrono::steady_clock;
static std::atomic<bool> running{true};
static double mono(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
static double wall(){return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}
static double stamp(const builtin_interfaces::msg::Time&t){return t.sec+t.nanosec*1e-9;}
static Json load(const std::string&p){std::ifstream f(p);if(!f)throw std::runtime_error("cannot read "+p);Json j;f>>j;return j;}
static std::string bytes(const std::string&p){std::ifstream f(p);if(!f)throw std::runtime_error("cannot read "+p);return {std::istreambuf_iterator<char>(f),{}};}
static gos6d::Vec vec(const Json&j){if(!j.is_array()||j.size()!=3)throw std::invalid_argument("xyz profile shape");return gos6d::Vec(j[0].get<double>(),j[1].get<double>(),j[2].get<double>());}
static float read_float(const std::uint8_t*p,bool big){std::uint32_t u;std::memcpy(&u,p,4);const std::uint16_t one=1;if(big!=(*reinterpret_cast<const std::uint8_t*>(&one)==0))u=__builtin_bswap32(u);float v;std::memcpy(&v,&u,4);return v;}
static int field(const Cloud&c,const std::string&name){int offset=-1;for(auto&f:c.fields)if(f.name==name){if(f.datatype!=7||std::uint64_t(f.offset)+4>c.point_step)throw std::invalid_argument("cloud fields");offset=f.offset;}return offset;}
static gos6d::Points decode(const Cloud&c){
  std::uint64_t count=std::uint64_t(c.width)*c.height;
  if(!c.height||!c.point_step||c.row_step<std::uint64_t(c.width)*c.point_step||c.data.size()<std::uint64_t(c.row_step)*(c.height-1)+std::uint64_t(c.width)*c.point_step)throw std::invalid_argument("cloud layout");
  std::array<int,3>o{field(c,"x"),field(c,"y"),field(c,"z")};if(*std::min_element(o.begin(),o.end())<0)throw std::invalid_argument("missing xyz");
  gos6d::Points p;p.reserve(count);for(std::uint32_t row=0;row<c.height;++row)for(std::uint32_t col=0;col<c.width;++col){auto*b=c.data.data()+std::size_t(row)*c.row_step+std::size_t(col)*c.point_step;p.emplace_back(read_float(b+o[0],c.is_bigendian),read_float(b+o[1],c.is_bigendian),read_float(b+o[2],c.is_bigendian));}return p;
}
static Json xyz(const gos6d::Vec& p){return Json::array({p.x(),p.y(),p.z()});}
static void residual_fault(const gos6d::RegistrationCore& core,
                           const std::shared_ptr<gos6d::RegistrationCloud>& cloud,
                           const std::string& output){
  if(!cloud||core.odoms.empty())return;
  const auto odom=*std::min_element(core.odoms.begin(),core.odoms.end(),[&](const auto&a,const auto&b){return std::abs(a->stamp-cloud->stamp)<std::abs(b->stamp-cloud->stamp);});
  const auto roi=gos6d::registration_roi(cloud->decode(),odom->position,core.profile);
  gos6d::Points target;int oldest=core.state.matched,newest=0;
  for(const auto& r:core.state.reference){target.push_back(r.second.first);oldest=std::min(oldest,r.second.second);newest=std::max(newest,r.second.second);}
  const auto trace=gos6d::trace_residual(roi,target,core.profile);Json samples=Json::array();
  for(const auto& s:trace.samples)samples.push_back({{"roi_index",s.index},{"source_world",xyz(s.source)},
    {"nearest_world",s.found?xyz(s.nearest):Json()}, {"distance_m",std::isfinite(s.distance)?Json(s.distance):Json()}});
  std::ofstream f(output+"/registration_quality_faults.jsonl",std::ios::app);
  f<<Json({{"event","residual_diagnostic_replay"},{"source_stamp_s",cloud->stamp},{"wall_s",wall()},
    {"position",xyz(odom->position)},{"orientation",{odom->q[0],odom->q[1],odom->q[2],odom->q[3]}},
    {"roi_points",roi.size()},{"reference_points",target.size()},{"matched",core.state.matched},
    {"reference_oldest_matched",oldest},{"reference_newest_matched",newest},
    {"threshold_m",core.profile.residual_max},{"residual_cell_m",core.profile.residual_cell},
    {"recorded_p95_m",core.state.quality_p95.empty()?Json():Json(core.state.quality_p95.back())},
    {"replayed_p95_m",std::isfinite(trace.p95)?Json(trace.p95):Json()},{"samples",samples}}).dump()<<'\n';
  if(!f.good())throw std::runtime_error("residual diagnostic write failed");
}
static Cloud compact(const Cloud&in,const gos6d::RegistrationDecision&d,bool atomic_support=false){
  const bool tagged=atomic_support&&!d.point_roles.empty();
  if(!d.point_roles.empty()&&d.point_roles.size()!=d.indices.size())throw std::invalid_argument("point role cardinality");
  std::vector<size_t> selected;for(size_t j=0;j<d.indices.size();++j)if(atomic_support||d.point_roles.empty()||(d.point_roles[j]&1))selected.push_back(j);
  Cloud out;out.header=in.header;out.header.frame_id="gos_odom";out.height=1;out.width=selected.size();out.point_step=tagged?20:16;out.row_step=out.width*out.point_step;out.is_bigendian=false;out.is_dense=true;
  out.fields.resize(tagged?5:4);for(int i=0;i<4;++i){auto&f=out.fields[i];f.name=std::array<std::string,4>{"x","y","z","intensity"}[i];f.offset=4*i;f.datatype=7;f.count=1;}
  if(tagged){auto& f=out.fields[4];f.name=gos6d::point_role_field;f.offset=16;f.datatype=2;f.count=1;}out.data.resize(out.row_step);
  int intensity=-1;for(auto&f:in.fields)if(f.name=="intensity"&&f.datatype==7){intensity=f.offset;break;}
  if(intensity>=0&&std::uint64_t(intensity)+4>in.point_step)throw std::invalid_argument("intensity layout");
  for(std::size_t j=0;j<selected.size();++j){const auto member=selected[j],i=d.indices[member];const auto&p=d.points[i];float a[4]={float(p.x()),float(p.y()),float(p.z()),0.f};if(intensity>=0)a[3]=read_float(in.data.data()+(i/in.width)*in.row_step+(i%in.width)*in.point_step+intensity,in.is_bigendian);std::memcpy(out.data.data()+j*out.point_step,a,16);if(tagged)out.data[j*out.point_step+16]=d.point_roles[member];}return out;
}
static void configure(gos6d::RegistrationCore&core,const Json&r,const Json&policy,const Json&spatial,const Json&contract){
  auto&p=core.profile;
#define NUM(member,key) p.member=r.at(key).get<decltype(p.member)>()
  NUM(pose_recheck_m,"pose_recheck_m");NUM(pose_recheck_deg,"pose_recheck_deg");
  NUM(future_tolerance,"future_tolerance_s");NUM(pose_norm_tolerance,"pose_norm_tolerance");NUM(roi_xy_m,"roi_xy_m");NUM(roi_z_min,"roi_z_min_m");NUM(roi_z_max,"roi_z_max_m");NUM(minimum_points,"minimum_points");NUM(quality_period,"quality_period_frames");NUM(quality_start,"quality_start_frames");NUM(reference_retention,"reference_retention_frames");NUM(reference_leaf,"reference_leaf_m");NUM(residual_cell,"residual_cell_m");NUM(residual_max,"residual_max_m");NUM(residual_sample_count,"residual_sample_count");NUM(residual_quantile,"residual_quantile");NUM(confidence_frames,"confidence_frames");NUM(cloud_queue,"cloud_queue");NUM(odom_queue,"odom_queue");
#undef NUM
  p.common_roi_quality=r.value("common_roi_quality",false);
  p.minimum_common_roi_fraction=r.value("minimum_common_roi_fraction",.8);
  if(!std::isfinite(p.minimum_common_roi_fraction)||p.minimum_common_roi_fraction<.8||p.minimum_common_roi_fraction>1.)throw std::invalid_argument("invalid common ROI profile");
  p.overlap_aware_residual=r.value("overlap_aware_residual",false);
  p.residual_min_overlap_fraction=r.value("residual_min_overlap_fraction",.8);
  p.residual_min_overlap_samples=r.value("residual_min_overlap_samples",96);
  if(p.overlap_aware_residual&&p.quality_period!=1)
    throw std::invalid_argument("overlap-aware registration requires checking every frame");
  if(!(p.residual_min_overlap_fraction>=.8&&p.residual_min_overlap_fraction<=1.&&
       p.residual_min_overlap_samples>=96&&p.residual_min_overlap_samples<=p.residual_sample_count))
    throw std::invalid_argument("invalid residual overlap profile");
  if(!(p.pose_recheck_m>0&&p.pose_recheck_deg>0&&p.pose_recheck_deg<=180.))throw std::invalid_argument("invalid pose recheck profile");
  p.max_pair_delta=contract.at("registration").at("max_pair_stamp_delta_s");p.source_max_age=contract.at("registration").at("max_scan_age_s");p.publish_period=policy.at("registered_scan_min_period_s");
  core.latest_paired=r.value("timing_optimized",false);if(core.latest_paired){const double budget=policy.at("source_timeout_s").get<double>()-policy.at("publish_period_s").get<double>();if(!std::isfinite(budget)||budget<=0)throw std::invalid_argument("registration downstream budget");p.source_max_age=std::min(p.source_max_age,budget);}
  if(contract.at("registration").at("frame")!="gos_odom"||policy.at("frame")!="gos_odom")throw std::invalid_argument("registration frame contract");
  for(auto&v:r.items())if(v.value().is_number()&&!std::isfinite(v.value().get<double>()))throw std::invalid_argument("nonfinite runtime profile");
  if(!(p.minimum_points>0&&p.quality_period>0&&p.quality_start>0&&p.reference_retention>0&&p.reference_leaf>0&&p.residual_cell>0&&p.residual_sample_count>0&&p.residual_quantile>=0&&p.residual_quantile<=1&&p.cloud_queue>0&&p.odom_queue>0&&p.publish_period>0&&p.publish_period<=p.source_max_age&&p.max_pair_delta>=0&&p.roi_z_min<p.roi_z_max))throw std::invalid_argument("invalid registration profile");
  core.spatial.mode=gos6d::parse_spatial_mode(spatial.value("mode",std::string("body_voxel_sphere")));
  core.spatial.offset=vec(spatial.at("base_in_lio_xyz_m"));
  if(core.spatial.mode==gos6d::SpatialMode::GravityAlignedFrontOriginals){
    core.spatial.front_x_min=spatial.at("front_roi_x_min_m");core.spatial.front_x_max=spatial.at("front_roi_x_max_m");core.spatial.front_half_width=spatial.at("front_roi_half_width_m");
    core.spatial.imu_z_min=spatial.at("imu_z_min_m");core.spatial.imu_z_max=spatial.at("imu_z_max_m");
  }else{
    core.spatial.center=vec(spatial.at("front_lidar_center_base_m"));core.spatial.radius=spatial.at("radius_m");core.spatial.leaf=spatial.at("leaf_m");
  }
  if(spatial.contains("current_support")){
    const auto& support=spatial.at("current_support");core.spatial.current_support=support.at("enabled").get<bool>();
    if(core.spatial.current_support){
      core.spatial.support_x_min=support.at("min_x_m");core.spatial.support_x_max=support.at("max_x_m");core.spatial.support_half_width=support.at("half_width_m");
      const auto& sp=core.spatial;
      if(sp.mode!=gos6d::SpatialMode::GravityAlignedFrontOriginals||!std::isfinite(sp.support_x_min)||!std::isfinite(sp.support_x_max)||!std::isfinite(sp.support_half_width)||
         sp.support_x_min>=sp.front_x_min||sp.support_x_max!=sp.front_x_max||sp.support_half_width!=sp.front_half_width||sp.support_x_min < -p.roi_xy_m)throw std::invalid_argument("invalid current support profile");
    }
  }
  gos6d::spatial_indices({},gos6d::Vec::Zero(),Eigen::Vector4d(0,0,0,1),core.spatial);
}
int main(int argc,char**argv){
  if(argc!=9){std::cerr<<"registration RUNTIME POLICY SPATIAL CONTRACT SOURCE_DDS OUTPUT_DDS SECONDS OUTPUT_DIR\n";return 2;}
  Json result={{"scope","C++ guarded registration/original-point prefilter; domain0 -> domain87; no motor API"},{"pass",false},{"motor_commands",0}};
  const std::string output=std::string(argv[8])+"/registration.json";
  if(std::ifstream(output).good()){std::cerr<<"new output required\n";return 2;}
  int status=1;
  std::shared_ptr<rclcpp::Context>source_context,output_context;gos6d::RegistrationCore core;
  try{
    const bool diagnostics=gos6d::extra_diagnostics_enabled();
    Json runtime=load(argv[1]);configure(core,runtime,load(argv[2]),load(argv[3]),load(argv[4]));
    const double seconds=std::stod(argv[7]),tick=runtime.at("timer_s"),status_period=runtime.at("status_period_s"),fresh=runtime.at("status_fresh_s"),health_start=runtime.at("health_start_s"),health_gap=runtime.at("health_gap_s");
    if(!(seconds>=0&&seconds<=120&&tick>0&&status_period>0&&fresh>0&&health_start>0&&health_gap>0))throw std::invalid_argument("duration/timer profile; seconds=0 means continuous");
    // Foxy's default DDS factory profile is process-global. Preserve the
    // original domain separation and require the same profile bytes here.
    if(bytes(argv[5])!=bytes(argv[6]))throw std::invalid_argument("registration contexts require matching DDS profiles");
    setenv("ROS_LOCALHOST_ONLY","0",1);setenv("FASTRTPS_DEFAULT_PROFILES_FILE",argv[5],1);setenv("ROS_DOMAIN_ID","0",1);
    source_context=std::make_shared<rclcpp::Context>();source_context->init(0,nullptr);auto source=std::make_shared<rclcpp::Node>("staircase_gos_local_inputs",rclcpp::NodeOptions().context(source_context));
    setenv("ROS_DOMAIN_ID","87",1);setenv("FASTRTPS_DEFAULT_PROFILES_FILE",argv[6],1);output_context=std::make_shared<rclcpp::Context>();output_context->init(0,nullptr);auto out=std::make_shared<rclcpp::Node>("staircase_gos_perception_inputs",rclcpp::NodeOptions().context(output_context));
    rclcpp::ExecutorOptions source_options;source_options.context=source_context;rclcpp::executors::SingleThreadedExecutor source_executor(source_options);source_executor.add_node(source);
    rclcpp::ExecutorOptions output_options;output_options.context=output_context;rclcpp::executors::SingleThreadedExecutor output_executor(output_options);output_executor.add_node(out);
    const std::string prefix="/staircase_gos_direct",input=prefix+"/lio";
    auto cloud_pub=out->create_publisher<Cloud>(prefix+"/registered_point_cloud",1);auto odom_pub=out->create_publisher<Odom>(prefix+"/odometry",10);auto tf_pub=out->create_publisher<geometry_msgs::msg::TransformStamped>(prefix+"/transform",10);auto scan_pub=out->create_publisher<staircase_msgs::msg::RegisteredScan>(prefix+"/registered_scan",rclcpp::QoS(1).reliable());auto status_pub=out->create_publisher<std_msgs::msg::String>(prefix+"/source_status",10);
    gos6d::RegistrationLiveness liveness;
    gos6d::RegistrationEvidence evidence(std::string(argv[8])+"/registration_evidence");
    gos6d::SourceIdentityGuard cloud_identity,odom_identity;
    bool source_identity_failed=false;
    std::uint64_t cloud_count=0,odom_count=0;double last_cloud=-1,last_odom=-1,last_publish=-1;int fault_count=0,quality_fault_count=0;
    gos6d::TimingTrace trace(std::string(argv[8])+"/registration.timing.bin",diagnostics&&runtime.value("timing_trace",false));
    std::ofstream events;if(diagnostics)events.open(std::string(argv[8])+"/registration.events.jsonl");uint64_t event_count=0;double max_cloud_gap=0,max_cloud_age=0,max_publish_gap=0;
    auto fail_identity=[&](const char* channel,const char* reason){
      if(source_identity_failed)return;
      source_identity_failed=true;
      core.state.blocked_reason="source_identity_failed";
      core.state.last_rejection=core.state.blocked_reason;
      ++core.state.rejected[core.state.blocked_reason];
      core.state.confidence=0;core.state.quality_ok=false;
      core.clouds.clear();core.odoms.clear();core.state.reference.clear();
      core.state.reference_voxels=0;core.selected_cloud.reset();core.selected_odom.reset();
      if(diagnostics)events<<Json({{"event","source_identity_failed"},{"wall_s",wall()},
        {"channel",channel},{"reason",reason},{"last_accepted_stamp",core.state.last_stamp}}).dump()<<std::endl;
      ++event_count;
    };
    auto callback_identity=[&](gos6d::SourceIdentityGuard& guard,const rclcpp::MessageInfo& info,const char* channel){
      if(source_identity_failed)return false;
      const auto& gid=info.get_rmw_message_info().publisher_gid;
      guard.observe(gid.data,sizeof(gid.data));
      if(guard.failed())fail_identity(channel,guard.reason());
      return !source_identity_failed;
    };
    auto graph_identity=[&](const std::string& topic,gos6d::SourceIdentityGuard& guard,const char* channel){
      const auto pubs=source->get_publishers_info_by_topic(topic);
      if(pubs.size()!=1||pubs[0].node_name()!="staircase_gos_lio"||!guard.pinned())return false;
      const auto& gid=pubs[0].endpoint_gid();
      if(!guard.matches(gid.data(),gid.size())){
        guard.block("source_graph_gid_changed");fail_identity(channel,guard.reason());return false;
      }
      return !source_identity_failed;
    };
    auto cloud_sub=source->create_subscription<Cloud>(input+"/cloud_world",rclcpp::QoS(1),[&](Cloud::SharedPtr m,const rclcpp::MessageInfo& info){if(!callback_identity(cloud_identity,info,"cloud"))return;double now=mono(),gap=last_cloud<0?0:now-last_cloud,age=wall()-stamp(m->header.stamp);max_cloud_gap=std::max(max_cloud_gap,gap);max_cloud_age=std::max(max_cloud_age,age);if(diagnostics&&event_count<1000&&(gap>core.profile.source_max_age/2||age>core.profile.source_max_age/2)){events<<Json({{"event","lio_cloud_receipt"},{"wall_s",wall()},{"source_stamp_s",stamp(m->header.stamp)},{"receipt_gap_s",gap},{"entry_age_s",age},{"cloud_count",cloud_count+1}}).dump()<<std::endl;++event_count;}++cloud_count;last_cloud=now;auto c=std::make_shared<gos6d::RegistrationCloud>();c->stamp=stamp(m->header.stamp);c->receipt_mono=now;c->source_stamp=gos6d::RegistrationStamp{m->header.stamp.sec,m->header.stamp.nanosec};c->frame=m->header.frame_id;c->payload=m;c->decode=[m](){return decode(*m);};core.add_cloud(c);auto tr=gos6d::TimingTrace::row();tr.v[gos6d::Kind]=0;tr.v[gos6d::Wall]=c->stamp+age;tr.v[gos6d::Mono]=now;tr.v[gos6d::Stamp]=c->stamp;tr.v[gos6d::Age]=age;tr.v[gos6d::PublishGap]=gap;tr.v[gos6d::QueueAfter]=core.clouds.size();tr.v[gos6d::OdomDepth]=core.odoms.size();trace.put(tr,"lio_cloud_receipt");if(trace.enabled())trace.put(gos6d::registration_receipt_row(*c->source_stamp,now,false),"lio_cloud_identity");});
    auto odom_sub=source->create_subscription<Odom>(input+"/odom",10,[&](Odom::SharedPtr m,const rclcpp::MessageInfo& info){if(!callback_identity(odom_identity,info,"odometry"))return;++odom_count;last_odom=mono();auto o=std::make_shared<gos6d::RegistrationOdom>();o->stamp=stamp(m->header.stamp);o->receipt_mono=last_odom;o->source_stamp=gos6d::RegistrationStamp{m->header.stamp.sec,m->header.stamp.nanosec};o->frame=m->header.frame_id;o->position={m->pose.pose.position.x,m->pose.pose.position.y,m->pose.pose.position.z};o->q={m->pose.pose.orientation.x,m->pose.pose.orientation.y,m->pose.pose.orientation.z,m->pose.pose.orientation.w};o->payload=m;core.add_odom(o);if(trace.enabled())trace.put(gos6d::registration_receipt_row(*o->source_stamp,last_odom,true),"lio_odom_receipt");});
    auto publish_status=[&](){std_msgs::msg::String m;m.data=Json({{"source","gos_local_lio"},{"frame","gos_odom"},{"active",!liveness.stalled&&core.state.blocked_reason.empty()&&last_publish>=0&&mono()-last_publish<fresh},{"blocked_reason",core.state.blocked_reason.empty()?Json():Json(core.state.blocked_reason)},{"registration_stalled",liveness.stalled},{"source_identity_failed",source_identity_failed},{"forwarded",core.state.forwarded},{"rejected",core.state.rejected},{"evidence_dropped",evidence.dropped()},
      {"evidence_write_failed",evidence.failed()},{"quality_checks",core.state.quality_checks},
      {"residual_p95_m",std::isfinite(core.state.last_residual)?Json(core.state.last_residual):Json()},
      {"residual_threshold_m",core.profile.residual_max},
      {"quality_metric",core.profile.overlap_aware_residual?"overlap_supported_p95_v1":"full_source_p95"},
      {"quality_current_roi_points",core.state.quality_current_roi_points},{"quality_common_roi_points",core.state.quality_common_roi_points},
      {"quality_common_roi_fraction",core.state.quality_common_roi_fraction},{"common_roi_quality",core.profile.common_roi_quality},
      {"residual_overlap_fraction",core.state.overlap.fraction},{"residual_overlap_matches",core.state.overlap.matches},
      {"last_rejection",core.state.last_rejection}}).dump();status_pub->publish(m);};
    std::signal(SIGTERM,[](int){running=false;});std::signal(SIGINT,[](int){running=false;});
    double started=mono(),next_status=started;gos6d::Cadence cadence(started,tick,core.latest_paired);Json phases={{"calls",0},{"total_s",0.},{"max_s",0.}};
    std::ofstream(std::string(argv[8])+"/registration.ready.json")<<Json({{"pid",getpid()},{"source_domain",0},{"output_domain",87},{"wall_s",wall()},{"spatial_mode",gos6d::spatial_mode_name(core.spatial.mode)}}).dump()<<'\n';
    gos6d::RegistrationExecutorTrace executor_trace;
    while(running&&(seconds==0||mono()-started<seconds)){
      double source_spin_begin=trace.enabled()?mono():0;source_executor.spin_some();double source_spin_end=trace.enabled()?mono():0;output_executor.spin_some();double now=mono();
      if(trace.enabled())executor_trace.observe(source_spin_begin,source_spin_end,now);
      if(cadence.due(now)){double t=mono(),wall_started=wall(),prior_publish=last_publish;auto queue_before=core.clouds.size();auto diagnostic_cloud=core.clouds.empty()?std::shared_ptr<gos6d::RegistrationCloud>():core.clouds.front();auto d=core.forward(wall(),[&](){return graph_identity(input+"/cloud_world",cloud_identity,"cloud")&&graph_identity(input+"/odom",odom_identity,"odometry");});diagnostic_cloud=core.selected_cloud;
        if(core.selected_cloud)evidence.record(core,d,wall_started,t);
        auto pair_timing=gos6d::registration_pair_row(core,t);pair_timing.v[gos6d::Wall]=wall_started;pair_timing.v[gos6d::Valid]=d.code;
        std::array<double,4> publish_begin{},publish_end{};
        if(d.code==gos6d::RegistrationDecision::Publish){auto c=std::static_pointer_cast<Cloud>(d.cloud->payload);auto o=*std::static_pointer_cast<Odom>(d.odom->payload);auto pc=compact(*c,d);o.header.frame_id="gos_odom";o.child_frame_id="base_link_gos";publish_begin[0]=trace.enabled()?mono():0;odom_pub->publish(o);publish_end[0]=trace.enabled()?mono():0;geometry_msgs::msg::TransformStamped tf;tf.header=o.header;tf.child_frame_id="gos_odom";tf.transform.rotation.w=1.;publish_begin[1]=trace.enabled()?mono():0;tf_pub->publish(tf);publish_end[1]=trace.enabled()?mono():0;publish_begin[2]=trace.enabled()?mono():0;cloud_pub->publish(pc);publish_end[2]=trace.enabled()?mono():0;staircase_msgs::msg::RegisteredScan pair;pair.cloud=core.spatial.current_support?compact(*c,d,true):pc;pair.odometry=o;publish_begin[3]=trace.enabled()?mono():0;scan_pub->publish(pair);publish_end[3]=trace.enabled()?mono():0;double published_at=mono(),gap=last_publish<0?0:published_at-last_publish;max_publish_gap=std::max(max_publish_gap,gap);if(diagnostics&&event_count<1000&&gap>core.profile.source_max_age/2){events<<Json({{"event","registered_publish"},{"wall_s",wall()},{"source_stamp_s",d.cloud->stamp},{"publish_gap_s",gap},{"end_age_s",wall()-d.cloud->stamp},{"forward_s",published_at-t}}).dump()<<std::endl;++event_count;}last_publish=published_at;
          if(trace.enabled())for(int i=0;i<4;++i)trace.put(gos6d::registration_publish_row(pair_timing,static_cast<gos6d::RegistrationTimingKind>(gos6d::RegistrationPublishOdom+i),publish_begin[i],publish_end[i]),std::array<const char*,4>{"publish_odometry","publish_transform","publish_cloud","publish_registered_scan"}[i]);}

        if(diagnostics&&d.code==gos6d::RegistrationDecision::Reject&&fault_count<10){Json os=Json::array();for(auto&o:core.odoms)os.push_back({{"stamp",o->stamp},{"frame",o->frame},{"p",{o->position.x(),o->position.y(),o->position.z()}},{"q",{o->q[0],o->q[1],o->q[2],o->q[3]}}});std::ofstream f(std::string(argv[8])+"/registration_faults.jsonl",std::ios::app);f<<Json({{"reason",d.reason},{"ros_now",wall()},{"monotonic",mono()},{"last_accepted_stamp",core.state.last_stamp},{"odometry",os}}).dump()<<'\n';++fault_count;}
        if(diagnostics&&d.code==gos6d::RegistrationDecision::Reject&&d.reason=="registration_residual"&&quality_fault_count<10){++quality_fault_count;try{residual_fault(core,diagnostic_cloud,argv[8]);}catch(const std::exception& e){std::cerr<<"residual diagnostic failed: "<<e.what()<<'\n';}}
        auto tr=gos6d::TimingTrace::row();tr.v[gos6d::Wall]=wall_started;tr.v[gos6d::Mono]=t;tr.v[gos6d::QueueBefore]=queue_before;tr.v[gos6d::QueueAfter]=core.clouds.size();tr.v[gos6d::OdomDepth]=core.odoms.size();tr.v[gos6d::PairDelta]=core.selected_pair_delta;tr.v[gos6d::Valid]=d.code;tr.v[gos6d::Kind]=1;tr.v[gos6d::Lateness]=cadence.lateness;tr.v[gos6d::Skipped]=cadence.skipped;tr.v[gos6d::DroppedStale]=core.dropped_stale;tr.v[gos6d::DroppedSuperseded]=core.dropped_superseded;
        auto observed=core.selected_cloud?core.selected_cloud:core.clouds.empty()?std::shared_ptr<gos6d::RegistrationCloud>():core.clouds.front();if(observed){tr.v[gos6d::Stamp]=observed->stamp;tr.v[gos6d::Receipt]=observed->receipt_mono;tr.v[gos6d::Age]=wall_started-observed->stamp;tr.v[gos6d::Wait]=t-observed->receipt_mono;if(!std::isfinite(core.selected_pair_delta)&&!core.odoms.empty()){double delta=std::numeric_limits<double>::infinity();for(const auto&o:core.odoms)delta=std::min(delta,std::abs(o->stamp-observed->stamp));tr.v[gos6d::PairDelta]=delta;}}if(d.code==gos6d::RegistrationDecision::Publish&&prior_publish>=0)tr.v[gos6d::PublishGap]=last_publish-prior_publish;tr.v[gos6d::Compute]=mono()-t;trace.put(tr,d.reason.empty()?"waiting_or_empty":d.reason);
        if(trace.enabled()){trace.put(pair_timing,d.reason.empty()?"waiting_or_empty":d.reason);trace.put(executor_trace.row(),"executor_window");executor_trace={};}
        double elapsed=mono()-t;phases["calls"]=phases["calls"].get<int>()+1;phases["total_s"]=phases["total_s"].get<double>()+elapsed;phases["max_s"]=std::max(phases["max_s"].get<double>(),elapsed);
      }
      if(now>=next_status){publish_status();next_status=now+status_period;}
      const auto health_event=liveness.observe(now,started,last_publish,health_start,health_gap);
      if(diagnostics&&health_event!=gos6d::RegistrationLiveness::None&&event_count<1000){events<<Json({{"event",liveness.stalled?"registration_waiting_for_valid_input":"registration_input_recovered"},{"wall_s",wall()},{"last_rejection",core.state.last_rejection},{"published_age_s",last_publish<0?Json():Json(now-last_publish)},{"continuous",seconds==0}}).dump()<<std::endl;++event_count;}
      if(liveness.stalled&&seconds!=0)throw std::runtime_error("local registered input unavailable; fail closed");
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    publish_status();result["elapsed_s"]=mono()-started;result["input_counts"]={{"cloud",cloud_count},{"odom",odom_count}};result["input_receipt_age_s"]={{"cloud",last_cloud<0?Json():Json(mono()-last_cloud)},{"odom",last_odom<0?Json():Json(mono()-last_odom)}};result["forward_timing"]=phases;
    result["timing_max_s"]={{"cloud_receipt_gap",max_cloud_gap},{"cloud_entry_age",max_cloud_age},{"registered_publish_gap",max_publish_gap}};result["diagnostic_events"]=event_count;
    result["source_identity_failed"]=source_identity_failed;result["pass"]=!source_identity_failed&&core.state.forwarded>=100&&!core.state.quality_p95.empty()&&std::all_of(core.state.quality_p95.begin(),core.state.quality_p95.end(),[&](double d){return std::isfinite(d)&&d<=core.profile.residual_max;});status=result["pass"].get<bool>()?0:1;
  }catch(const std::exception&e){result["error"]=e.what();std::cerr<<e.what()<<'\n';}
  const auto&s=core.state;result["pose_rechecks"]=s.pose_rechecks;result["matched"]=s.matched;result["forwarded"]=s.forwarded;result["confidence"]=s.confidence;result["quality_ok"]=s.quality_ok;result["quality_p95_m"]=s.quality_p95;result["rejected"]=s.rejected;result["last_rejection"]=s.last_rejection;result["reference_voxels"]=s.reference.size();result["prefilter_frames"]=s.prefilter_frames;result["prefilter_input_total"]=s.prefilter_input_total;result["prefilter_output_total"]=s.prefilter_output_total;result["prefilter_radius_total"]=s.prefilter_radius_total;
  if(source_context&&source_context->is_valid())source_context->shutdown("finite registration exit");if(output_context&&output_context->is_valid())output_context->shutdown("finite registration exit");
  std::ofstream f(output);f<<result.dump(2)<<'\n';return f.good()?status:1;
}
