#define main legacy_fsm_test_main
#include "staircase_fsm_no_motor_test.cpp"
#undef main
#include <condition_variable>

struct Barrier {
    std::mutex mutex;
    std::condition_variable changed;
    bool entered=false,released=false;
    void stop() {
        std::unique_lock<std::mutex> lock(mutex);
        if(entered)return;
        entered=true;changed.notify_all();
        if(!changed.wait_for(lock,std::chrono::seconds(2),[&]{return released;}))
            throw std::runtime_error("diagnostic barrier timeout");
    }
    void wait() {
        std::unique_lock<std::mutex> lock(mutex);
        require(changed.wait_for(lock,std::chrono::seconds(1),[&]{return entered;}),"worker did not reach barrier");
    }
    void release() {std::lock_guard<std::mutex> lock(mutex);released=true;changed.notify_all();}
};
static json measured(double stamp,unsigned seq,unsigned pub,bool edge) {
    return {{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},
        {"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},
        {"epoch","bundle_worker_no_motor"},{"source_seq",seq},{"publish_seq",pub},
        {"source_stamp_s",stamp},{"features",edge?json::array({1.,.16,.5,0.,0.,0.}):json::array({0.,0.,0.,0.,0.,0.})},
        {"source_valid",true},{"processing_ok",true},{"valid",true},{"policy_input",true},
        {"observation_status",edge?"stairs_detected":"no_stairs_detected"},
        {"tracker_applied",true},{"fixture",false}};
}
int main(int argc,char** argv) {try{
    if(argc!=3)throw std::runtime_error("usage: policy_bundle_worker_test CASE model.onnx");
    const std::string name=argv[1];
    require(name=="expire_commit"||name=="expire_selection"||name=="expire_run"||name=="fault_recovery"||name=="publisher_expire"||name=="publisher_fault","unknown case");
    setenv("M20_POLICY_PATH",argv[2],1);setenv("M20_V11_FEATURE_CONTRACT","v11_signed_edges_v2",1);
    rclcpp::init(0,nullptr);
    const json input={{"robot",{{"joint_pos",std::array<float,16>{}},{"joint_vel",std::array<float,16>{}},
        {"rpy",std::array<float,3>{}},{"omega",std::array<float,3>{}}}},{"recorded_6d",std::array<float,6>{}}};
    auto robot=std::make_shared<CaptureRobot>(input);
    robot->bundle_store=std::make_shared<m20::v11::ObservationStore>(m20::v11::ObservationSource::Staircase);
    auto user=std::make_shared<FixtureUser>();user->usr_cmd_->forward_vel_scale=.2f;
    auto data=std::make_shared<ControllerData>();data->ri_ptr=robot;data->uc_ptr=user;
    auto control=std::make_shared<qw::RLControlState>(RobotName::M20,"bundle_worker_test",data);
    const double wall=m20::alignment::wall(),mono=now();
    const auto original=measured(wall,1,1,true);
    const double expiry_wall=wall+.12;
    auto put=[&](const json& p){return robot->bundle_store->UpdatePacket(p.dump(),"v11_signed_edges_v2",m20::alignment::wall(),now(),true);};
    require(put({{"schema",2},{"current",original},{"retained",{{"packet",original},{"expires_stamp_s",expiry_wall}}}}),"initial bundle");
    const double expiry=robot->ReadV11Observation().lease.geometry_deadline_s;
    Barrier barrier;
    if(name=="expire_selection")control->BeforeWorkerSelectionForDiagnostics=[&]{barrier.stop();};
    if(name=="expire_commit"||name=="fault_recovery")control->BeforeCommitForDiagnostics=[&]{barrier.stop();};
    if(name=="expire_run")control->AfterRunSnapshotForDiagnostics=[&]{
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(expiry+.002))));
    };
    if(name=="publisher_expire"||name=="publisher_fault")robot->BeforePublisherGuardForDiagnostics=[&]{barrier.stop();};
    control->OnEnter();
    struct Cleanup {std::shared_ptr<qw::RLControlState> c;Barrier& b;~Cleanup(){b.release();c->OnExit();}} cleanup{control,barrier};
    control->Run();
    if(name!="expire_run") {
        barrier.wait();
        if(name=="fault_recovery"||name=="publisher_fault")require(!put(json::object()),"fault must reject");
        else std::this_thread::sleep_until(std::chrono::steady_clock::time_point(
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(expiry+.002))));
        auto retained=original;retained["publish_seq"]=2;
        const auto current=measured(m20::alignment::wall(),2,2,false);
        require(put({{"schema",2},{"current",current},{"retained",{{"packet",retained},{"expires_stamp_s",expiry_wall}}}}),"new current health");
        require(robot->snapshot().empty(),"barrier must precede any command");
        barrier.release();
        if(name=="fault_recovery"||name=="publisher_fault") {
            const double wait_end=now()+.05;
            while(robot->snapshot().empty()&&now()<wait_end)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            require(data->perception_fault_latched.load()&&!robot->snapshot().empty(),
                "worker commit must catch recovered fault without Run sampling it");
        }
    }
    const double stop=now()+.08;
    while(now()<stop){control->Run();std::this_thread::sleep_for(std::chrono::milliseconds(5));}
    control->OnExit();
    const auto commands=robot->snapshot();
    require(!commands.empty(),"worker must make progress after boundary");
    if(name=="fault_recovery"||name=="publisher_fault") {
        require(data->perception_fault_latched.load(),"fault followed by recovery must latch");
        for(const auto& p:commands)require(p.command.col(0).isZero(),"no actor command after fault");
    }else {
        require(!data->perception_fault_latched.load(),"geometry lifecycle must not latch");
        for(const auto& p:commands)require(!p.command.col(0).isZero(),"geometry lifecycle must not command damping");
        require(control->LastObservationAfterExitForDiagnostics().tail(6).isZero(0),"next actual worker tensor must be zero");
        if(name=="expire_commit"||name=="expire_selection")require(commands.front().mono>=expiry,"no pre-boundary command after forced wait");
        if(name=="expire_commit"||name=="publisher_expire")require(commands.front().inference_id>1,"expired first inference must never publish");
    }
    const auto count=commands.size();std::this_thread::sleep_for(std::chrono::milliseconds(10));
    require(robot->snapshot().size()==count,"no post-exit command");
    rclcpp::shutdown();
    std::cout<<"BUNDLE_WORKER_PASS case="<<name<<" commands="<<count<<" latched="<<data->perception_fault_latched.load()
        <<" scope=actual_RL_worker_capture_interface_no_motors\n";
    return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
