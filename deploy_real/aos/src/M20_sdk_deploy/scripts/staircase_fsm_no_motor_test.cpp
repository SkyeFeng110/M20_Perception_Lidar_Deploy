// Actual Qw FSM/200Hz loop/RL worker with compile-time excluded hardware/UDP.
// Recorded AOS state is a fixture; ideal feedback and source deadlines are
// synthetic. This tests software command flow, never physical SDK handoff.
#ifndef M20_FSM_NO_MOTOR_TEST
#error This executable must exclude all hardware and UDP command factories.
#endif
#include "quadruped_wheel/qw_state_machine.hpp"
#include "v11_observation_store.hpp"
#include <fstream>

using namespace types;
using nlohmann::json;
MotionStateFeedback StateBase::msfb_ = MotionStateFeedback();
static double now() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
static void require(bool condition, const char* reason) {
    if (!condition) throw std::runtime_error(reason);
}
static VecXf vector(const json& j, size_t size) {
    require(j.is_array() && j.size() == size, "fixture vector shape");
    VecXf v(size);
    for (size_t i = 0; i < size; ++i) v(i) = j[i].get<float>();
    require(v.allFinite(), "fixture finite");
    return v;
}

struct Submission { double mono; uint8_t state; MatXf command; std::uint64_t inference_id=0; };
class CaptureRobot final : public interface::RobotInterface {
    std::mutex mutex_;
    VecXf q_, dq_, features_;
    Vec3f rpy_, omega_;
    double anchor_ = now();
public:
    std::atomic<bool> valid{true};
    std::atomic<double> deadline{0};
    std::shared_ptr<m20::v11::ObservationStore> bundle_store;
    unsigned stop_calls=0; bool stop_context_alive=true;
    std::vector<Submission> submissions;
    explicit CaptureRobot(const json& input): RobotInterface("no_motor_fixture", 16) {
        q_ = vector(input.at("robot").at("joint_pos"), 16);
        dq_ = vector(input.at("robot").at("joint_vel"), 16);
        rpy_ = vector(input.at("robot").at("rpy"), 3);
        omega_ = vector(input.at("robot").at("omega"), 3);
        features_ = vector(input.at("recorded_6d"), 6);
    }
    void Start() override {}
    void Stop() override { ++stop_calls; stop_context_alive &= rclcpp::ok(); }
    double GetInterfaceTimeStamp() override { return 1.+8.*(now()-anchor_); }
    double GetImuTimestamp() override { return GetInterfaceTimeStamp(); }
    VecXf GetJointPosition() override { std::lock_guard<std::mutex> lock(mutex_); return q_; }
    VecXf GetJointVelocity() override { return dq_; }
    VecXf GetJointTorque() override { return VecXf::Zero(16); }
    Vec3f GetImuRpy() override { return rpy_; }
    Vec3f GetImuAcc() override { return Vec3f(0,0,9.81f); }
    Vec3f GetImuOmega() override { return omega_; }
    VecXf GetContactForce() override { return VecXf::Zero(4); }
    bool IsV11ObservationValid() override { return valid.load() && now() < deadline.load(); }
    void ResetV11Observation() override {
        if (bundle_store) bundle_store->Reset();
        deadline.store(0);
    }
    interface::V11ObservationSnapshot ReadV11Observation() override {
        if (bundle_store) {
            const auto s=bundle_store->Read(now());
            interface::V11ObservationSnapshot r;
            r.observation=VecXf::Zero(6);
            std::copy(s.features.begin(),s.features.end(),r.observation.data());
            r.valid=s.valid;r.age_seconds=s.age_seconds;r.steady_deadline_seconds=s.steady_deadline_seconds;
            r.source=s.source;r.lease=s.lease;r.reason=s.reason;return r;
        }
        const double d = deadline.load();
        return {features_, valid.load() && now() < d, 0.f, d};
    }
    void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) override {
        require(input.rows()==16 && input.cols()==5 && input.allFinite(), "bad command matrix");
        std::lock_guard<std::mutex> lock(mutex_);
        submissions.push_back({now(), StateBase::msfb_.GetCurrentState(), input,m20::alignment::context().inference_id});
        // Deliberately ideal fixture feedback, not a dynamics simulation.
        if (!input.col(0).isZero()) q_ = input.col(1);
    }
    std::function<void()> BeforePublisherGuardForDiagnostics;
    m20::v11::CommitResult SetPolicyJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input,
            const m20::v11::CommitRequest& request) override {
        if(BeforePublisherGuardForDiagnostics)BeforePublisherGuardForDiagnostics();
        if(!bundle_store)return RobotInterface::SetPolicyJointCommand(input,request);
        return bundle_store->GuardedCommit(request, now,
            [&](const m20::v11::CommitResult&){SetJointCommand(input);});
    }
    std::vector<Submission> snapshot() { std::lock_guard<std::mutex> lock(mutex_); return submissions; }
};
class FixtureUser final : public interface::UserCommandInterface {
public:
    FixtureUser(): UserCommandInterface(RobotName::M20) {}
    void Start() override {}
    void Stop() override {}
    UserCommand* GetUserCommand() override { usr_cmd_->time_stamp.store(now()); return usr_cmd_; }
};

int main(int argc, char** argv) {
    if (argc != 4) return 2; // CASE FIXTURE.json OUTPUT.json; model supplied by environment.
    const std::string name = argv[1];
    const bool invalid_entry = name=="invalid_entry";
    const bool stand_loss = name=="stand_source_loss";
    const bool expiry = name=="rl_source_expiry";
    const bool explicit_recovery = name=="rl_explicit_recovery";
    const bool recovery = name=="rl_loss_recovery_latched" || explicit_recovery;
    const bool reverse = name=="rl_reverse_damping";
    const bool lie_key = name=="rl_lie_key";
    const bool idle_lie_key = name=="idle_lie_key";
    const bool trial_end = name=="trial_end_latch";
    const bool worker_exception = name=="policy_worker_exception";
    const bool setup_exception = name=="setup_exception_after_start";
    if (!invalid_entry && !stand_loss && !expiry && !recovery && !reverse && !lie_key && !idle_lie_key && !trial_end && !worker_exception && !setup_exception && name!="rl_exit") return 2;
    std::ifstream file(argv[2]); json input; file >> input;
    rclcpp::init(0, nullptr);
    auto robot = std::make_shared<CaptureRobot>(input);
    auto user = std::make_shared<FixtureUser>();
    auto fsm = std::make_shared<qw::QwStateMachine>(RobotName::M20, RemoteCommandType::kKeyBoard, robot, user);
    bool started = false;
    std::shared_ptr<ControllerData> shared_data;
    std::string failure;
    double fault_at = 0;
    double rearm_at = 0;
    int recovery_count = 0;
    bool idle_lie_down_command = false;
    try {
        fsm->Start(); started = true;
        shared_data = fsm->current_controller_->data_ptr_;
        if(setup_exception) throw std::runtime_error("expected_setup_exception");
        fsm->run_thread_ = std::thread([&]{ fsm->RunThread(); });
        auto wait = [&](auto predicate, double timeout, bool renew) {
            const double end = now()+timeout;
            while (now() < end) {
                if (renew) robot->deadline.store(now()+.3); // Each renewal is a NEW synthetic fixture source.
                if (predicate()) return true;
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            return predicate();
        };
        require(wait([&]{return user->usr_cmd_->safe_control_mode.load()==0;}, 4., true), "startup health gate did not arm");
        user->usr_cmd_->forward_vel_scale.store(.2f); // Counterfactual model input, never sent to a robot.
        if (invalid_entry) robot->valid.store(false);
        if (idle_lie_key) {
            user->usr_cmd_->target_mode.store(uint8_t(RobotMotionState::LieDown));
            idle_lie_down_command = wait([&]{
                const auto commands=robot->snapshot();
                return StateBase::msfb_.GetCurrentState()==RobotMotionState::LieDown &&
                    std::any_of(commands.begin(), commands.end(), [](const Submission& row) {
                        return row.state==RobotMotionState::LieDown &&
                            row.command(0,0)>0 && row.command(1,0)>0 && row.command(2,0)>0 &&
                            row.command(4,0)>0 && row.command(5,0)>0 && row.command(6,0)>0 &&
                            row.command(8,0)>0 && row.command(9,0)>0 && row.command(10,0)>0 &&
                            row.command(12,0)>0 && row.command(13,0)>0 && row.command(14,0)>0;
                    });
            }, .5, true);
            require(idle_lie_down_command, "R1 from idle did not enter lie-down and publish its leg trajectory");
        } else {
        user->usr_cmd_->target_mode.store(uint8_t(RobotMotionState::StandingUp));
        if (invalid_entry) {
            require(wait([&]{return shared_data->perception_fault_latched.load();}, .15, false), "invalid entry not latched");
        } else {
            require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::StandingUp;}, .2, true), "stand transition missing");
            if (stand_loss) {
                std::this_thread::sleep_for(std::chrono::milliseconds(30));
            } else {
                user->usr_cmd_->target_mode.store(uint8_t(RobotMotionState::RLControlMode));
                require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::RLControlMode;}, 2., true), "RL transition missing");
                const double end=now()+.08;
                wait([&]{return now()>=end;}, .1, true);
            }
            if (stand_loss || recovery) {
                fault_at=now(); robot->valid.store(false);
            } else if (expiry) {
                fault_at=robot->deadline.load(); // Do not renew this original source.
            } else if (reverse || lie_key) {
                fault_at=now(); user->usr_cmd_->target_mode.store(uint8_t(lie_key?RobotMotionState::LieDown:RobotMotionState::JointDamping));
            } else if (worker_exception) {
                fault_at=now();
                std::static_pointer_cast<qw::RLControlState>(fsm->GetStateControllerPtr(StateName::kRLControl))->InjectPolicyExceptionForDiagnostics=true;
            } else if (trial_end) {
                fault_at=now();
                std::lock_guard<std::mutex> lock(shared_data->joint_command_mutex);
                shared_data->perception_fault_latched.store(true);
            }
            if (stand_loss || recovery || expiry || reverse || lie_key || trial_end || worker_exception) {
#ifndef M20_STATIONARY_TRIAL
                if(lie_key) {
                    require(wait([&]{
                        const auto commands=robot->snapshot();
                        return StateBase::msfb_.GetCurrentState()==RobotMotionState::LieDown &&
                            !commands.empty() && commands.back().command.col(0).isZero() &&
                            (commands.back().command.col(2).array()>0).all();
                    },.5,true),"R1 did not enter lie-down and reach its damping phase");
                } else
#endif
                require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::JointDamping;}, .5, reverse||lie_key||trial_end||worker_exception), "fault/reverse did not enter damping");
                if (recovery) {
                    robot->valid.store(true);
                    const double end=now()+.06;
                    wait([&]{return now()>=end;}, .08, true);
                    require(StateBase::msfb_.GetCurrentState()==RobotMotionState::JointDamping, "source recovery auto-rearmed");
                    if (explicit_recovery) {
                        user->usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                        wait([]{return false;}, .04, true);
                        require(shared_data->perception_fault_latched.load(), "L1 without R2 cleared fault");
                        robot->valid = false;
                        user->usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                        user->usr_cmd_->damping_reset_seq.fetch_add(1);
                        wait([]{return false;}, .04, false);
                        require(!shared_data->perception_fault_latched.load(), "R2 did not clear historical latch while source invalid");
                        require(StateBase::msfb_.GetCurrentState()!=RobotMotionState::RLControlMode &&
                            StateBase::msfb_.GetCurrentState()!=RobotMotionState::StandingUp,
                            "R2 enabled high gain with invalid source");
                        require(user->usr_cmd_->forward_vel_scale.load()==0.f &&
                            user->usr_cmd_->side_vel_scale.load()==0.f &&
                            user->usr_cmd_->turnning_vel_scale.load()==0.f,"R2 retained old velocity request");
                        require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::WaitingForStand;}, 1., false),
                            "reset could not return to idle with invalid source");
                        user->usr_cmd_->target_mode = uint8_t(RobotMotionState::StandingUp);
                        require(wait([&]{return shared_data->perception_fault_latched.load();}, .2, false),
                            "new stand request bypassed current source fault");
                        robot->valid = true;
                        wait([]{return false;}, .04, true);
                        require(shared_data->perception_fault_latched.load(), "failed R2 reset became deferred automatic reset");
                        for (int cycle=0; cycle<2; ++cycle) {
                            user->usr_cmd_->target_mode = uint8_t(RobotMotionState::JointDamping);
                            user->usr_cmd_->damping_reset_seq.fetch_add(1);
                            require(wait([&]{return !shared_data->perception_fault_latched.load();}, .2, true), "fresh R2 did not clear recovered fault");
                            require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::WaitingForStand;}, 1., true), "reset did not return to idle");
                            wait([]{return false;}, .04, true);
                            require(StateBase::msfb_.GetCurrentState()==RobotMotionState::WaitingForStand, "R2 auto-stood");
                            if (!rearm_at) rearm_at=now();
                            user->usr_cmd_->target_mode=uint8_t(RobotMotionState::StandingUp);
                            require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::StandingUp;}, .2, true), "recovery L1 did not stand");
                            user->usr_cmd_->forward_vel_scale.store(.2f);
                            user->usr_cmd_->target_mode=uint8_t(RobotMotionState::RLControlMode);
                            require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::RLControlMode;}, 2., true), "recovery L2 did not enter RL");
                            const auto before=robot->snapshot().size();
                            require(wait([&]{const auto rows=robot->snapshot();return rows.size()>before && rows.back().inference_id>0;}, .2, true), "recovery produced no new policy output");
                            ++recovery_count;
                            if(cycle==0){
                                robot->valid=false;
                                require(wait([&]{return StateBase::msfb_.GetCurrentState()==RobotMotionState::JointDamping;}, .2, false), "second fault did not damp");
                                robot->valid=true;
                                wait([]{return false;}, .04, true);
                                require(shared_data->perception_fault_latched.load(), "old reset was reused after second fault");
                            }
                        }
                    }
                }
            }
        }
        }
    } catch (const std::exception& error) { failure=error.what(); }
#ifdef M20_STATIONARY_TRIAL
    fsm->stationary_loop_stop_=true;
#else
    rclcpp::shutdown();
#endif
    if (fsm->run_thread_.joinable()) fsm->run_thread_.join();
    if (started) fsm->current_controller_->OnExit();
    const auto exit_count=robot->snapshot().size();
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    const bool no_post_exit_write=robot->snapshot().size()==exit_count;
    if (started) fsm->Stop();
#ifdef M20_STATIONARY_TRIAL
    const bool live_cleanup=robot->stop_calls==1 && robot->stop_context_alive;
    rclcpp::shutdown();
#else
    const bool live_cleanup=true;
#endif
    const auto all=robot->snapshot();
    size_t high_gain=0, damping=0, high_after_damping=0, rl_high_gain=0, high_before_rearm=0;
    bool rl_column_semantics=true;
    double first_damping=0;
    json commands=json::array();
    for (const auto& entry:all) {
        const auto& c=entry.command;
        const bool high=!c.col(0).isZero();
        const bool damp=c.col(0).isZero() && c.col(1).isZero() && c.col(3).isZero() && c.col(4).isZero() && (c.col(2).array()>0).all();
        if (high) { ++high_gain; if (first_damping) { ++high_after_damping; if (!rearm_at || entry.mono<rearm_at) ++high_before_rearm; } }
        if (high && entry.state==RobotMotionState::RLControlMode && (!fault_at || entry.mono<fault_at)) {
            ++rl_high_gain;
            for (int i=0;i<16;++i) {
                if (i%4==3) rl_column_semantics &= c(i,0)==0.f;
                else rl_column_semantics &= c(i,0)>0.f && c(i,3)==0.f;
                rl_column_semantics &= c(i,2)>0.f && c(i,4)==0.f;
            }
        }
        if (damp && entry.mono>=fault_at) { ++damping; if (!first_damping) first_damping=entry.mono; }
        json matrix=json::array();
        for (int i=0;i<c.rows();++i) matrix.push_back({c(i,0),c(i,1),c(i,2),c(i,3),c(i,4)});
        commands.push_back({{"mono_s",entry.mono},{"state",entry.state},{"matrix",matrix}});
    }
    const bool latched=fsm->current_controller_->data_ptr_->perception_fault_latched.load();
    bool actor_input_checked=true;
    VecXf actor_obs;
    if (rl_high_gain>0) {
        actor_obs=std::static_pointer_cast<qw::RLControlState>(
            fsm->GetStateControllerPtr(StateName::kRLControl))->LastObservationAfterExitForDiagnostics();
#ifdef M20_STATIONARY_TRIAL
        actor_input_checked=actor_obs.size()==63 && actor_obs.segment(6,3).isZero() && actor_obs.tail(6).isZero();
#else
        actor_input_checked=actor_obs.size()==63 && std::abs(actor_obs(6)-.2f)<1e-6f;
#endif
    }
    const bool expects_damping=invalid_entry || stand_loss || recovery || expiry || reverse || lie_key || trial_end || worker_exception;
    const bool passed=live_cleanup && (setup_exception ? failure=="expected_setup_exception" : failure.empty()) && no_post_exit_write && actor_input_checked && ((invalid_entry||setup_exception) ? high_gain==0 : high_gain>0)
        && (invalid_entry || stand_loss || idle_lie_key || setup_exception || (rl_high_gain>0 && rl_column_semantics))
        && (!expects_damping || (damping>0 && high_before_rearm==0))
        && (explicit_recovery ? recovery_count==2 && !latched && high_after_damping>0 :
            ((reverse||lie_key) ? !latched : (expects_damping ? latched : !latched)));
    json result={{"case",name},{"pass",passed},{"failure",failure},{"high_gain_submissions",high_gain},
        {"damping_submissions_after_fault",damping},{"high_gain_after_first_damping",high_after_damping},
        {"latched",latched},{"recovery_count",recovery_count},{"high_before_rearm",high_before_rearm},{"no_writes_after_state_exit",no_post_exit_write},{"fault_mono_s",fault_at},
        {"rl_high_gain_before_fault",rl_high_gain},{"rl_column_semantics",rl_column_semantics},
        {"actor_input_checked",actor_input_checked},{"idle_lie_down_command",idle_lie_down_command},
        {"live_cleanup",live_cleanup},{"Stop_calls",robot->stop_calls},{"Stop_context_alive",robot->stop_context_alive},
        {"counterfactual_forward_command",.2},{"fixture_nonzero_6d",input.at("recorded_6d")},
        {"first_damping_mono_s",first_damping},{"commands",commands},{"motor_publishers_created",0},
        {"scope","actual Qw FSM/RunThread/RL worker, recorded-state fixture + ideal feedback, compile-time no hardware/UDP; NOT SDK or physical test"}};
    std::ofstream(argv[3]) << result.dump(2) << '\n';
    std::cout << "FSM_NO_MOTOR " << name << " pass=" << passed << " high=" << high_gain << " damping=" << damping << " failure=" << failure << '\n';
    return passed ? 0 : 1;
}
