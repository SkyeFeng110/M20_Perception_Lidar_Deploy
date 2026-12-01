// Native DDS identities, real state payload, and command silence. No publishers.
#include <rclcpp/rclcpp.hpp>
#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/joints_data_cmd.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "json.hpp"
#include "probe_discovery.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <thread>
using Clock=std::chrono::steady_clock;
using Json=nlohmann::json;
static double mono(){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();}
int main(int argc,char**argv){try{
 rclcpp::init(argc,argv);auto node=std::make_shared<rclcpp::Node>("m20_deployment_readonly_probe");
 const char* e=getenv("M20_JOINT_STATE_TOPIC");std::string topic=e?e:"/JOINTS_DATA";
 if(topic!="/JOINTS_DATA")throw std::runtime_error("Control preflight requires /JOINTS_DATA watchdog stream");
 auto qos=rclcpp::QoS(1).best_effort().durability_volatile();uint64_t joints=0,imus=0,commands=0,changes=0,imu_changes=0;double jlast=0,ilast=0,jgap=0,igap=0,max_temperature=0;int64_t stamp=-1,imu_stamp=-1;bool finite=true;Json identity_fault=nullptr;
 auto js=node->create_subscription<drdds::msg::JointsData>(topic,qos,[&](drdds::msg::JointsData::SharedPtr m){auto now=mono();if(joints)jgap=std::max(jgap,now-jlast);jlast=now;++joints;int64_t s=int64_t(m->header.stamp.sec)*1000000000+m->header.stamp.nanosec;if(s!=stamp)++changes;stamp=s;for(auto&j:m->data.joints_data){finite=finite&&std::isfinite(j.position)&&std::isfinite(j.velocity)&&std::isfinite(j.torque)&&std::isfinite(j.motion_temp)&&std::isfinite(j.driver_temp);max_temperature=std::max({max_temperature,double(j.motion_temp),double(j.driver_temp)});}});
 auto is=node->create_subscription<sensor_msgs::msg::Imu>("/IMU",qos,[&](sensor_msgs::msg::Imu::SharedPtr m){auto now=mono();if(imus)igap=std::max(igap,now-ilast);ilast=now;++imus;int64_t s=int64_t(m->header.stamp.sec)*1000000000+m->header.stamp.nanosec;if(s!=imu_stamp)++imu_changes;imu_stamp=s;for(double x:{m->orientation.x,m->orientation.y,m->orientation.z,m->orientation.w,m->angular_velocity.x,m->angular_velocity.y,m->angular_velocity.z,m->linear_acceleration.x,m->linear_acceleration.y,m->linear_acceleration.z})finite=finite&&std::isfinite(x);});
 auto cs=node->create_subscription<drdds::msg::JointsDataCmd>("/JOINTS_CMD",qos,[&](drdds::msg::JointsDataCmd::SharedPtr){++commands;});
 auto endpoints=[](const auto& infos){Json rows=Json::array();for(const auto& info:infos){Json gid=Json::array();for(auto byte:info.endpoint_gid())gid.push_back(byte);rows.push_back({{"node",info.node_name()},{"namespace",info.node_namespace()},{"gid",gid}});}return rows;};
 Json identity_snapshot=nullptr;
 rclcpp::executors::SingleThreadedExecutor executor;executor.add_node(node);double start=mono(),next_graph=start;bool reset=false;m20probe::Discovery discovery;auto identity=[&](){auto c=node->get_publishers_info_by_topic("/JOINTS_CMD"),d=node->get_publishers_info_by_topic(topic);bool bare=c.empty()||c[0].node_name()=="_CREATED_BY_BARE_DDS_APP_",same=false;if(c.size()==1&&d.size()==1){const auto&a=c[0].endpoint_gid();const auto&b=d[0].endpoint_gid();same=std::equal(a.begin(),a.begin()+12,b.begin());}identity_snapshot={{"command_publishers",endpoints(c)},{"state_publishers",endpoints(d)}};return m20probe::classify(c.size(),d.size(),bare,same);};
 while(rclcpp::ok()&&!discovery.failed&&!discovery.complete(mono()-start)){
  executor.spin_some();auto now=mono();
  if(now>=next_graph){
   if(discovery.observe(now-start,identity())){
    joints=imus=changes=imu_changes=0;jlast=ilast=jgap=igap=0;stamp=imu_stamp=-1;reset=true;
    // Keep command and nonfinite faults seen during discovery; never erase them.
   }
   if(discovery.failed)identity_fault={{"reason",discovery.reason},{"observed_after_s",now-start},{"endpoints",identity_snapshot}};
   next_graph=now+.1;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
 }
 double now=mono();bool final_identity=identity()==m20probe::Identity::Ready;bool ok=discovery.complete(now-start)&&reset&&joints>=100&&changes==joints&&imus>=100&&imu_changes==imus&&commands==0&&finite&&jlast>0&&ilast>0&&now-jlast<.05&&now-ilast<.05&&jgap<.05&&igap<.05&&identity_fault.is_null()&&final_identity;
 std::cout<<Json({{"discovery_ready_after_s",discovery.ready_at},{"observation_elapsed_s",discovery.ready_at<0?0:now-start-discovery.ready_at},{"probe_revision","bounded_discovery_v1"}}).dump()<<'\n';
 std::cout<<Json({{"pass",ok},{"scope","read_only_no_joint_commands"},{"joint_frames",joints},{"joint_stamp_changes",changes},{"imu_frames",imus},{"imu_stamp_changes",imu_changes},{"max_motor_or_driver_temperature_c",max_temperature},{"command_frames",commands},{"joint_max_gap_s",jgap},{"imu_max_gap_s",igap},{"joint_last_age_s",now-jlast},{"imu_last_age_s",now-ilast},{"finite",finite},{"identity_fault",identity_fault},{"identity_snapshot",identity_snapshot}}).dump()<<'\n';rclcpp::shutdown();return ok?0:1;
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
