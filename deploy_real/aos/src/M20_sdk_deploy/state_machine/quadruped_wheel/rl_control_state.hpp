/**
 * @file rl_control_state.hpp
 * @brief rl policy runnning state for quadruped-wheel robot
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once
#include "state_base.h"
#include "policy_runner_base.hpp"
#include "m20_policy_runner.hpp"
#include "robot_interface.h"
#include "user_command_interface.h"
#include "json.hpp"
#include "basic_function.hpp"

namespace qw {
    class RLControlState : public StateBase {
    private:
        RobotBasicState rbs_[2];
        std::atomic<int> rbs_write_index_{0};
        std::mutex rbs_mutex_;
        int getrbsReadIndex() const { return 1 - rbs_write_index_.load(std::memory_order_acquire); }

        std::atomic<int> state_run_cnt_{-1};
        std::uint64_t admitted_fault_generation_ = 0;

        std::shared_ptr<PolicyRunnerBase> policy_ptr_;
        std::shared_ptr<M20PolicyRunner> m20_policy_;

        std::thread run_policy_thread_;
        std::atomic<bool> start_flag_{true};

        float policy_cost_time_ = 1;

        Eigen::MatrixXf acc_rot = Eigen::MatrixXf::Zero(20, 3);
        int acc_rot_count = 0;

        void UpdateRobotObservation() {
            std::lock_guard<std::mutex> lock(rbs_mutex_);
            int write_idx = rbs_write_index_.load(std::memory_order_relaxed);
            RobotBasicState& buffer = rbs_[write_idx];

            buffer.base_rpy = ri_ptr_->GetImuRpy();
            buffer.base_rot_mat = RpyToRm(buffer.base_rpy);
            buffer.base_omega = ri_ptr_->GetImuOmega();
            buffer.base_acc = ri_ptr_->GetImuAcc();
            buffer.joint_pos = ri_ptr_->GetJointPosition();
            buffer.joint_vel = ri_ptr_->GetJointVelocity();
            buffer.joint_tau = ri_ptr_->GetJointTorque();
            buffer.lidar_observation = ri_ptr_->GetLidarObservation();
            buffer.lidar_valid = ri_ptr_->IsLidarObservationValid();
            buffer.lidar_age_seconds = ri_ptr_->GetLidarObservationAgeSeconds();
            buffer.depth_observation = ri_ptr_->GetDepthObservation();
            buffer.depth_valid = ri_ptr_->IsDepthObservationValid();
            buffer.depth_age_seconds = ri_ptr_->GetDepthObservationAgeSeconds();
            const auto v11_snapshot = ri_ptr_->ReadV11Observation();
            interface::CopyV11Observation(buffer, v11_snapshot);

            // 储存
            buffer.flt_base_acc_mat.row(acc_rot_count) = buffer.base_acc.transpose();
            acc_rot_count += 1;
            acc_rot_count = acc_rot_count % 20;

            rbs_write_index_.store(1 - write_idx,  std::memory_order_release);
        }

        void PolicyRunner() {
            int run_cnt_record = -1;
            while (start_flag_) {
#if defined(M20_STATIONARY_TRIAL) && defined(M20_FSM_NO_MOTOR_TEST)
                if (InjectPolicyExceptionForDiagnostics.exchange(false))
                    throw std::runtime_error("expected policy worker exception");
#endif
                if (data_ptr_->perception_fault_latched.load(std::memory_order_acquire)) {
                    std::this_thread::sleep_for(std::chrono::microseconds(100));
                    continue;
                }
                const int state_run_cnt = state_run_cnt_.load(std::memory_order_acquire);
                if (state_run_cnt % policy_ptr_->decimation_ == 0 && state_run_cnt != run_cnt_record) {
                    timespec start_timestamp, end_timestamp;
                    clock_gettime(CLOCK_MONOTONIC, &start_timestamp);
                    RobotBasicState observation;
                    {
                        std::lock_guard<std::mutex> lock(rbs_mutex_);
                        observation = rbs_[getrbsReadIndex()];
                    }
                    const bool v11_required = m20_policy_->GetV11ObservationDim() == 6;
#ifdef M20_FSM_NO_MOTOR_TEST
                    if (BeforeWorkerSelectionForDiagnostics) BeforeWorkerSelectionForDiagnostics();
#endif
                    if (v11_required)
                        interface::CopyV11Observation(observation, ri_ptr_->ReadV11Observation());
                    bool alignment_committed=false;
                    struct FinalizeAttempt {
                        M20PolicyRunner& runner;
                        bool& committed;
                        ~FinalizeAttempt() { runner.FinalizeAction(committed); }
                    } finalize_attempt{*m20_policy_, alignment_committed};
#ifdef M20_STATIONARY_TRIAL
                    // Separate supported stationary test binary only. Physical
                    // gamepad mode/reverse keys remain active; velocity cannot
                    // reach the actor even if a joystick is displaced.
                    const UserCommand zero_velocity{};
                    auto ra = policy_ptr_->getRobotAction(observation, zero_velocity);
#else
                    auto ra = policy_ptr_->getRobotAction(observation, *(uc_ptr_->GetUserCommand()));
#endif
                    
                    m20_policy_->RecordAlignmentInference(observation);
                    m20::alignment::PolicyScope alignment_scope(m20_policy_->AlignmentInferenceId(),observation.v11_source);
                    MatXf res = ra.ConvertToMat();
                    const char* decision_reason = "stopped_or_latched";
                    m20::v11::CommitResult publish_guard;bool policy_guarded=false;
#ifdef M20_FSM_NO_MOTOR_TEST
                    if (BeforeCommitForDiagnostics) BeforeCommitForDiagnostics();
#endif

                    {
                        std::lock_guard<std::mutex> lock(data_ptr_->joint_command_mutex);
                        if (start_flag_.load(std::memory_order_acquire) &&
                            !data_ptr_->perception_fault_latched.load(std::memory_order_acquire)) {
                            // The inference may have outlived the exact source
                            // copied into its buffer, or a bad callback arrived
                            // while it ran. A newer good source cannot renew it.
                            RobotBasicState latest;
                            if (v11_required)
                                interface::CopyV11Observation(latest, ri_ptr_->ReadV11Observation());
                            const auto now = m20::alignment::mono();
                            const auto selected = m20_policy_->V11Status(observation, now);
                            const auto current = m20_policy_->V11Status(latest, now);
                            const auto attempt = m20_policy_->AttemptStatus();
                            using Status = m20::v11::LeaseStatus;
                            const bool source_fault = v11_required &&
                                (selected == Status::Fault || current == Status::Fault ||
                                 observation.v11_lease.fault_generation != admitted_fault_generation_ ||
                                 latest.v11_lease.fault_generation != admitted_fault_generation_);
                            if (v11_required && (attempt == Status::Fault || source_fault)) {
                                decision_reason = "source_or_inference_fault_damping";
                                data_ptr_->perception_fault_latched.store(true, std::memory_order_release);
                                MatXf damping_cmd = MatXf::Zero(16, 5);
                                damping_cmd.col(2) = Vec4f(2.0f, 2.0f, 2.0f, 1.0f).replicate(4, 1);
                                ri_ptr_->SetJointCommand(damping_cmd);
                            } else if (attempt == Status::GeometryExpired || selected == Status::GeometryExpired) {
                                decision_reason = "geometry_expired_discard";
                            } else {
                                if (v11_required) {
                                    policy_guarded=true;
                                    publish_guard=ri_ptr_->SetPolicyJointCommand(res,
                                        {observation.v11_lease,observation.v11_steady_deadline_seconds,
                                         observation.v11_valid,admitted_fault_generation_});
                                    alignment_committed=publish_guard.committed;
                                    if (publish_guard.status==Status::Fault) {
                                        decision_reason="publisher_source_fault_damping";
                                        data_ptr_->perception_fault_latched.store(true,std::memory_order_release);
                                        MatXf damping_cmd=MatXf::Zero(16,5);
                                        damping_cmd.col(2)=Vec4f(2.0f,2.0f,2.0f,1.0f).replicate(4,1);
                                        ri_ptr_->SetJointCommand(damping_cmd);
                                    } else if (publish_guard.status==Status::GeometryExpired) {
                                        decision_reason="publisher_geometry_expired_discard";
                                    } else decision_reason="policy_command_committed";
                                } else {
                                    ri_ptr_->SetJointCommand(res);alignment_committed=true;
                                    decision_reason="policy_command_committed";
                                }
                            }
                        }
                    }
                    if(m20::alignment::Journal::global().enabled()){
                        m20::alignment::Event e;e.kind=m20::alignment::Kind::Decision;
                        e.inference_id=m20_policy_->AlignmentInferenceId();e.source=observation.v11_source;
                        e.mono_s=m20::alignment::mono();e.wall_s=m20::alignment::wall();e.accepted=alignment_committed;e.guard=publish_guard;e.policy_guarded=policy_guarded;
                        e.admitted_fault_generation=admitted_fault_generation_;
                        m20::alignment::reason(e,decision_reason);
                        m20::alignment::Journal::global().put(e);
                    }
                    run_cnt_record = state_run_cnt;
                    clock_gettime(CLOCK_MONOTONIC, &end_timestamp);
                    policy_cost_time_ = (end_timestamp.tv_sec - start_timestamp.tv_sec) * 1e3
                                        + (end_timestamp.tv_nsec - start_timestamp.tv_nsec) / 1e6;

                }
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            }
        }

    public:
#ifdef M20_FSM_NO_MOTOR_TEST
        // Call only after OnExit has joined the policy worker.
        std::atomic<bool> InjectPolicyExceptionForDiagnostics{false};
        std::function<void()> BeforeWorkerSelectionForDiagnostics, BeforeCommitForDiagnostics;
        std::function<void()> AfterRunSnapshotForDiagnostics;
        VecXf LastObservationAfterExitForDiagnostics() const {
            return m20_policy_->LastObservationForDiagnostics();
        }
#endif
        RLControlState(const RobotName &robot_name, const std::string &state_name,
                       std::shared_ptr<ControllerData> data_ptr) : StateBase(robot_name, state_name, data_ptr) {
            if (robot_name_ == RobotName::M20) {
                namespace fs = std::filesystem;
                fs::path model_path;
                const char* policy_override = std::getenv("M20_POLICY_PATH");
                if (policy_override != nullptr && policy_override[0] != '\0') {
                    model_path = fs::canonical(fs::path(policy_override));
                } else {
                    fs::path base = fs::path(__FILE__).parent_path();
                    model_path = fs::canonical(base / ".." / ".." / "policy" / "policy.onnx");
                }
                std::cout << "Loading M20 policy: " << model_path << std::endl;
                m20_policy_ = std::make_shared<M20PolicyRunner>("m20_policy", model_path.string());
            }

            policy_ptr_ = m20_policy_;
            if (!policy_ptr_) {
                std::cerr << "error policy" << std::endl;
                exit(0);
            }
            policy_ptr_->DisplayPolicyInfo();
            data_ptr_->v11_perception_required.store(
                m20_policy_ && m20_policy_->GetV11ObservationDim() == 6,
                std::memory_order_release);
        }

        ~RLControlState() {
            start_flag_.store(false, std::memory_order_release);
            if (run_policy_thread_.joinable()) {
                run_policy_thread_.join();
            }
        }

        virtual void OnEnter() {
            state_run_cnt_.store(-1, std::memory_order_release);
            policy_ptr_->OnEnter();
            admitted_fault_generation_ = ri_ptr_->ReadV11Observation().lease.fault_generation;
            start_flag_.store(true, std::memory_order_release);
#ifdef M20_STATIONARY_TRIAL
            run_policy_thread_ = std::thread([this] {
                try { PolicyRunner(); }
                catch (...) {
                    std::lock_guard<std::mutex> lock(data_ptr_->joint_command_mutex);
                    data_ptr_->perception_fault_latched.store(true, std::memory_order_release);
                }
            });
#else
            run_policy_thread_ = std::thread(std::bind(&RLControlState::PolicyRunner, this));
#endif
            StateBase::msfb_.UpdateCurrentState(RobotMotionState::RLControlMode);
        };

        virtual void OnExit() {
            start_flag_.store(false, std::memory_order_release);
            if (run_policy_thread_.joinable()) {
                run_policy_thread_.join();
            }
            state_run_cnt_.store(-1, std::memory_order_release);
        }

        virtual void Run() {
            UpdateRobotObservation();
            if (m20_policy_->GetV11ObservationDim() == 6) {
                RobotBasicState observation;
                {
                    std::lock_guard<std::mutex> lock(rbs_mutex_);
                    observation = rbs_[getrbsReadIndex()];
                }
#ifdef M20_FSM_NO_MOTOR_TEST
                if (AfterRunSnapshotForDiagnostics) AfterRunSnapshotForDiagnostics();
#endif
                if (m20_policy_->V11Status(observation, m20::alignment::mono()) == m20::v11::LeaseStatus::Fault ||
                    observation.v11_lease.fault_generation != admitted_fault_generation_) {
                    std::lock_guard<std::mutex> lock(data_ptr_->joint_command_mutex);
                    bool expected = false;
                    if (data_ptr_->perception_fault_latched.compare_exchange_strong(
                            expected, true, std::memory_order_acq_rel)) {
                        MatXf damping_cmd = MatXf::Zero(16, 5);
                        damping_cmd.col(2) = Vec4f(2.0f, 2.0f, 2.0f, 1.0f).replicate(4, 1);
                        ri_ptr_->SetJointCommand(damping_cmd);
                        std::cerr << "[SAFETY] V11 6D lost or invalid; latching failover "
                                     "until explicit R2 reset."
                                  << std::endl;
                    }
                    return;
                }
            }
            if (data_ptr_->perception_fault_latched.load(std::memory_order_acquire)) return;
            state_run_cnt_.fetch_add(1, std::memory_order_acq_rel);
        }

        virtual bool LoseControlJudge() {
            if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) return true;
            return PostureUnsafeCheck();
        }

        bool PostureUnsafeCheck() {
            Vec3f rpy = ri_ptr_->GetImuRpy();
            if (!rpy.allFinite() || std::abs(rpy(0)) > 30. / 180. * M_PI ||
                std::abs(rpy(1)) > 45. / 180. * M_PI) {
                std::cout << "Unsafe RL posture (deg): " << 180. / M_PI * rpy.transpose() << std::endl;
                return true;
            }
            return false;
        }

        virtual StateName GetNextStateName() {
            if (uc_ptr_->GetUserCommand()->safe_control_mode != 0) 
                return StateName::kJointDamping;
            if (data_ptr_->perception_fault_latched.load(std::memory_order_acquire))
                return StateName::kJointDamping;
            if (uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::LieDown))
                return StateName::kLieDown;
            
            return StateName::kRLControl;
        }
    };
};
