// Subscription-only comparison of the controller's Foxy executor lanes.
// No RobotInterface, command publisher, SDK calls, or source injection.
#include "v11_observation_store.hpp"
#include <rclcpp/rclcpp.hpp>
#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/battery_data.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <atomic>
#include <chrono>
#include <iostream>
#include <mutex>
#include <thread>
#ifdef M20_EXECUTOR_POLICY_PROBE
#include "m20_policy_runner.hpp"
#endif
using Json = nlohmann::json;
static double mono() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
struct Stream {
    uint64_t count = 0, changes = 0; double last = 0, stamp = -1, max_gap = 0;
    void receive(double now, double source) {
        if (last) max_gap = std::max(max_gap, now-last);
        last=now; ++count; if (source!=stamp) ++changes; stamp=source;
    }
    Json report(double now) const { return {{"count",count},{"stamp_changes",changes},{"last_age_s",last?Json(now-last):Json(nullptr)},{"max_gap_s",max_gap}}; }
};
int main(int argc,char**argv) { try {
    if(argc!=3&&argc!=4) throw std::runtime_error("single|multi SECONDS (10..120) [MODEL]");
    const std::string mode=argv[1]; int seconds=std::stoi(argv[2]);
    if((mode!="single"&&mode!="multi")||seconds<10||seconds>120) throw std::runtime_error("arguments");
    const char* contract=getenv("M20_V11_FEATURE_CONTRACT");
    if(!contract) throw std::runtime_error("contract required");
    int n=1; rclcpp::init(n,argv); auto node=std::make_shared<rclcpp::Node>("m20_executor_readonly_probe");
    auto joint_group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    auto imu_group=node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions joint_options,imu_options;
    joint_options.callback_group=joint_group; imu_options.callback_group=imu_group;
    m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase);
    std::mutex mutex; Stream joint,imu,packet; uint64_t accepted=0,expired_reads=0,reads=0;
    drdds::msg::JointsData::SharedPtr joints;
    sensor_msgs::msg::Imu::SharedPtr orientation;
    double max_invalid_span=0,invalid_since=0; bool seen_valid=false;
    auto qos=rclcpp::QoS(1).best_effort().durability_volatile();
    auto js=node->create_subscription<drdds::msg::JointsData>("/JOINTS_DATA",qos,[&](drdds::msg::JointsData::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex); joints=m; joint.receive(mono(),m->header.stamp.sec+m->header.stamp.nanosec*1e-9);
    },joint_options);
    auto is=node->create_subscription<sensor_msgs::msg::Imu>("/IMU",qos,[&](sensor_msgs::msg::Imu::SharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex); orientation=m; imu.receive(mono(),m->header.stamp.sec+m->header.stamp.nanosec*1e-9);
    },imu_options);
    // Match the production default callback lane for health and perception.
    auto hs=node->create_subscription<drdds::msg::BatteryData>("/BATTERY_DATA",10,[](drdds::msg::BatteryData::SharedPtr){});
    auto ps=node->create_subscription<std_msgs::msg::String>("/M20_V11_STAIRCASE_PACKET",rclcpp::QoS(2).best_effort().durability_volatile(),[&](std_msgs::msg::String::SharedPtr m) {
        const double now=mono(),wall=std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        const bool ok=store.UpdatePacket(m->data,contract,wall,now,node->count_publishers("/M20_V11_STAIRCASE_PACKET")==1);
        std::lock_guard<std::mutex> lock(mutex); packet.receive(now,now); accepted+=ok;
    });
    std::shared_ptr<rclcpp::Executor> executor;
    if(mode=="multi") executor=std::make_shared<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(),3);
    else executor=std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node); std::thread spin([&]{executor->spin();});
    uint64_t inferences=0,late_inferences=0; double max_inference_s=0;
#ifdef M20_EXECUTOR_POLICY_PROBE
    std::unique_ptr<M20PolicyRunner> runner;
    if(argc==4) { runner=std::make_unique<M20PolicyRunner>("readonly_executor_probe",argv[3]); runner->OnEnter(); }
#else
    if(argc==4) throw std::runtime_error("policy probe not enabled in this build");
#endif
    const double start=mono(); double next=start+1;
    double next_inference=start;
    while(rclcpp::ok()&&mono()-start<seconds) {
        double now=mono(); auto value=store.Read(now);
        if(value.valid) { seen_valid=true; if(invalid_since) max_invalid_span=std::max(max_invalid_span,now-invalid_since); invalid_since=0; }
        else if(seen_valid) { ++expired_reads; if(!invalid_since) invalid_since=now; max_invalid_span=std::max(max_invalid_span,now-invalid_since); }
        ++reads;
#ifdef M20_EXECUTOR_POLICY_PROBE
        if(runner&&value.valid&&now>=next_inference) {
            RobotBasicState state; bool ready=false;
            {
                std::lock_guard<std::mutex> lock(mutex);
                if(joints&&orientation&&now-joint.last<.1&&now-imu.last<.1) {
                    const float dir[16]={1,1,-1,1,1,-1,1,-1,-1,1,-1,1,-1,-1,1,-1};
                    const float offset[16]={-25,-131,160,0,25,-131,160,0,-25,131,-160,0,25,131,-160,0};
                    state.joint_pos.resize(16); state.joint_vel.resize(16);
                    for(int i=0;i<16;++i) { state.joint_pos(i)=joints->data.joints_data[i].position*dir[i]+offset[i]*M_PI/180.; state.joint_vel(i)=joints->data.joints_data[i].velocity*dir[i]; }
                    Eigen::Quaternionf q(orientation->orientation.w,orientation->orientation.x,orientation->orientation.y,orientation->orientation.z);
                    q.normalize(); state.base_rot_mat=q.toRotationMatrix();
                    state.base_omega<<orientation->angular_velocity.x,orientation->angular_velocity.y,orientation->angular_velocity.z;
                    state.v11_observation=VecXf(6); for(int i=0;i<6;++i)state.v11_observation(i)=value.features[i];
                    state.v11_valid=value.valid; state.v11_age_seconds=value.age_seconds; state.v11_steady_deadline_seconds=value.steady_deadline_seconds;
                    ready=true;
                }
            }
            if(ready) {
                double begin=mono(); auto action=runner->getRobotAction(state,UserCommand{}); double cost=mono()-begin;
                if(!action.goal_joint_pos.allFinite()||!action.goal_joint_vel.allFinite()) throw std::runtime_error("nonfinite inference");
                ++inferences; late_inferences+=cost>=.02; max_inference_s=std::max(max_inference_s,cost);
            }
            next_inference=now+.02;
        }
#endif
        if(now>=next) { std::lock_guard<std::mutex> lock(mutex); std::cout<<Json({{"mode",mode},{"elapsed_s",now-start},{"valid",value.valid},{"reason",value.reason},{"joint",joint.report(now)},{"imu",imu.report(now)},{"packet",packet.report(now)},{"accepted",accepted},{"invalid_reads_after_ready",expired_reads},{"max_invalid_span_s",max_invalid_span}}).dump()<<std::endl; next=now+1; }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    executor->cancel(); spin.join(); executor->remove_node(node);
    const double now=mono(); const bool pass=seen_valid&&expired_reads==0&&packet.count==accepted&&joint.count>100&&imu.count>100&&joint.max_gap<.2&&imu.max_gap<.2;
    std::cout<<Json({{"summary",true},{"mode",mode},{"pass",pass},{"no_command_publishers",true},{"seconds",now-start},{"joint",joint.report(now)},{"imu",imu.report(now)},{"packet",packet.report(now)},{"accepted",accepted},{"reads",reads},{"invalid_reads_after_ready",expired_reads},{"max_invalid_span_s",max_invalid_span},{"inferences",inferences},{"late_inferences",late_inferences},{"max_inference_s",max_inference_s}}).dump()<<std::endl;
    rclcpp::shutdown(); return pass?0:1;
} catch(const std::exception&e) { std::cerr<<"EXECUTOR_PROBE=FAIL "<<e.what()<<'\n'; return 1; } }
