/**
 * @file state_machine_base.h
 * @brief state machine base class for different robot state machine control
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */

#pragma once

#include "state_base.h"
#include "safe_controller.hpp"

class TimeTool {
private:
    int tfd;    /**< Timer descriptor.*/
    int efd;    /**< Epoll descriptor.*/
    int fds, ret; /**< Variables used to initialize the timer.*/
    uint64_t value; /**< Variables used to initialize the timer.*/
    struct epoll_event ev, *evptr; /**< Variables used to initialize the timer.*/
    struct itimerspec time_intv;  /**< Variables used to initialize the timer.*/
public:
    timespec system_time; /**< A class for accurately obtaining time.*/
    /**
    * @brief Initialize timer, input cycle(ms).
    * @param Cycle time unit: ms
    */
    void time_init(int ms) {
        tfd = timerfd_create(CLOCK_MONOTONIC, 0);   //创建定时器
        if (tfd == -1) {
            printf("create timer fd fail \r\n");
        }
        time_intv.it_value.tv_sec = 0; //设定2s超时
        time_intv.it_value.tv_nsec = 1000 * 1000 * ms;
        time_intv.it_interval.tv_sec = time_intv.it_value.tv_sec;   //每隔2s超时
        time_intv.it_interval.tv_nsec = time_intv.it_value.tv_nsec;

        printf("timer start ...\n");
        timerfd_settime(tfd, 0, &time_intv, NULL);  //启动定时器

        efd = epoll_create1(0); //创建epoll实例
        if (efd == -1) {
            printf("create epoll fail \r\n");
            close(tfd);
        }

        evptr = (struct epoll_event *) calloc(1, sizeof(struct epoll_event));
        if (evptr == NULL) {
            printf("epoll event calloc fail \r\n");
            close(tfd);
            close(efd);
        }

        ev.data.fd = tfd;
        ev.events = EPOLLIN;    //监听定时器读事件，当定时器超时时，定时器描述符可读。
        epoll_ctl(efd, EPOLL_CTL_ADD, tfd, &ev); //添加到epoll监听队列中
    }

    /**
    * @brief Acquire interrupt signal
    * @return 1:Enter interrupt 0:no
    */
    int time_interrupt() {
        fds = epoll_wait(efd, evptr, 1, 10);
        if (evptr[0].events & EPOLLIN) {
            ret = read(evptr->data.fd, &value, sizeof(uint64_t));
            if (ret == -1) {
                printf("read return 1 -1, errno :%d \r\n", errno);
            }
            return 1;
        }
        return 0;
    } /**< Acquire interrupt signal.*/

    /**
    * @brief How long has it been
    * @param Initial time
    */
    double getCurrentTime(double start_time) {
        clock_gettime(1, &system_time);
        return system_time.tv_sec + system_time.tv_nsec / 1e9 - start_time;
    }

    /**
    * @brief Get current time
    */
    double get_start_time() {
        clock_gettime(1, &system_time);
        return system_time.tv_sec + system_time.tv_nsec / 1e9;
    } /**< Get start time.*/
};


class StateMachineBase {
private:
    std::uint64_t consumed_damping_reset_ = 0;

    void ConsumePerceptionRecovery() {
        auto* command = uc_ptr_->GetUserCommand();
        const auto request = command->damping_reset_seq.load(std::memory_order_acquire);
        if (request == consumed_damping_reset_) return;
        consumed_damping_reset_ = request;
        auto& data = *current_controller_->data_ptr_;
        const bool recover = (current_state_name_ == StateName::kJointDamping ||
                              current_state_name_ == StateName::kIdle);
        if (recover) {
            std::lock_guard<std::mutex> lock(data.joint_command_mutex);
            command->target_mode.store(uint8_t(RobotMotionState::JointDamping));
            command->forward_vel_scale.store(0.f);
            command->side_vel_scale.store(0.f);
            command->turnning_vel_scale.store(0.f);
            ri_ptr_->ResetV11Observation();
            data.perception_fault_latched.store(false, std::memory_order_release);
            std::cout << "[RECOVERY] Explicit R2 reset cleared source history; "
                         "waiting for valid source and fresh L1/L2.\n";
        } else {
            auto expected = uint8_t(RobotMotionState::StandingUp);
            command->target_mode.compare_exchange_strong(expected,
                uint8_t(RobotMotionState::JointDamping));
            std::cerr << "[RECOVERY] Request consumed outside damping/idle; safety="
                      << int(command->safe_control_mode.load()) << '\n';
        }
    }
    /* data */
    static bool IsHighGainState(StateName state) {
        return state == StateName::kStandUp || state == StateName::kRLControl ||
               state == StateName::kLieDown;
    }

    bool perception_degraded_notice_=false;
    bool LatchV11FailureFor(StateName state) {
        auto& data = *current_controller_->data_ptr_;
        if (!IsHighGainState(state) ||
            !data.v11_perception_required.load(std::memory_order_acquire)) {
            return false;
        }
        const auto observation = ri_ptr_->ReadV11Observation();
        if (observation.valid) {
            const bool degraded=observation.lease.selection==m20::v11::FeatureSelection::DegradedHold;
            if (!degraded || IsHighGainState(current_state_name_)) {
                if (degraded!=perception_degraded_notice_) {
                    std::cerr << (degraded?"[PERCEPTION] Short loss: continuing policy with held terrain; age_s=":"[PERCEPTION] Fresh measured source restored; age_s=")
                              << observation.age_seconds << std::endl;
                    perception_degraded_notice_=degraded;
                }
                return false;
            }
            // Hold sustains an existing episode; fresh perception is required to stand again.
        }
        std::lock_guard<std::mutex> lock(data.joint_command_mutex);
        if (!data.perception_fault_latched.exchange(true, std::memory_order_acq_rel)) {
            MatXf damping_cmd = MatXf::Zero(16, 5);
            damping_cmd.col(2) = Vec4f(2.0f, 2.0f, 2.0f, 1.0f).replicate(4, 1);
            ri_ptr_->SetJointCommand(damping_cmd);
            std::cerr << "[SAFETY] V11 6D invalid in high-gain state; "
                         "latching damping until explicit R2 reset. reason="
                      << observation.reason << " age_s=" << observation.age_seconds
                      << " source_deadline=" << observation.steady_deadline_seconds
                      << std::endl;
        }
        return true;
    }
public:
    StateMachineBase(const RobotType &robot_type) : robot_type_(robot_type) {

    }

    virtual ~StateMachineBase() {}

    virtual void Start() = 0;

    virtual void Run() {
        run_thread_ = std::thread(&StateMachineBase::RunThread, this);
        // /JOINTS_DATA and bridged /M20_IMU_BRIDGE are high-rate M20 state streams.
        // A SingleThreadedExecutor can leave both callback queues unserviced
        // for the complete 200 ms safety window under load.  Their callback
        // groups are independent, so give the node dedicated executor lanes.
        rclcpp::executors::MultiThreadedExecutor executor(
            rclcpp::ExecutorOptions(), 3);
        executor.add_node(ri_ptr_->get_node());
        executor.spin();
        executor.remove_node(ri_ptr_->get_node());

        if (run_thread_.joinable()) 
            run_thread_.join();
    }

#ifdef M20_STATIONARY_TRIAL
    // Separate trial lifecycle: stop/join the sole command loop before hardware Stop.
    std::atomic<bool> stationary_loop_stop_{false};
    std::atomic<bool> stationary_admitted_{true};
#endif
    virtual void RunThread() {
        set_timer.time_init(5);
        startTime = set_timer.get_start_time();

        while (rclcpp::ok()
#ifdef M20_STATIONARY_TRIAL
               && !stationary_loop_stop_.load()
#endif
        ) {
            if (set_timer.time_interrupt()) {
                ri_ptr_->RefreshRobotData();

                LatchV11FailureFor(current_state_name_);

                // Stop, R2, and a latched perception fault take effect before
                // the old state can publish another high-gain command.
                const auto* command = uc_ptr_->GetUserCommand();
#ifdef M20_STATIONARY_TRIAL
                // No lie-down transition is part of the supported stand/zero
                // velocity test; reverse input always requests damping.
                if (!stationary_admitted_.load() || command->target_mode == uint8_t(RobotMotionState::LieDown))
                    uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::JointDamping);
#endif
                const bool force_damping = command->safe_control_mode != 0 ||
                    command->target_mode == uint8_t(RobotMotionState::JointDamping) ||
                    command->damping_reset_seq.load(std::memory_order_acquire) != consumed_damping_reset_ ||
                    (current_controller_->data_ptr_->perception_fault_latched.load(
                        std::memory_order_acquire));
                if (force_damping && current_state_name_ != StateName::kJointDamping &&
                    current_state_name_ != StateName::kIdle) {
                    current_controller_->OnExit();
                    current_controller_ = GetStateControllerPtr(StateName::kJointDamping);
                    current_controller_->OnEnter();
                    current_state_name_ = StateName::kJointDamping;
                }

                ConsumePerceptionRecovery();

                current_controller_->Run();

                if (current_controller_->LoseControlJudge()){
                    next_state_name_ = StateName::kJointDamping;
                } 
                else {
                    next_state_name_ = current_controller_->GetNextStateName();
                }

#ifdef M20_STATIONARY_TRIAL
                // Enforce the state graph after any concurrent gamepad update.
                if (next_state_name_ == StateName::kLieDown || !stationary_admitted_.load())
                    next_state_name_ = StateName::kJointDamping;
#endif
                if (LatchV11FailureFor(next_state_name_)) {
                    next_state_name_ = StateName::kJointDamping;
                }

                if (next_state_name_ != current_state_name_) {
                    current_controller_->OnExit();
                    std::cout << current_controller_->state_name_ << " ------------> ";
                    current_controller_ = GetStateControllerPtr(next_state_name_);
                    std::cout << current_controller_->state_name_ << std::endl;
                    current_controller_->OnEnter();
                    current_state_name_ = next_state_name_;
                }
                ++run_cnt_;
            }
        }
    }

    virtual void Stop() = 0;

    virtual std::shared_ptr<StateBase> GetStateControllerPtr(StateName state_name) = 0;
    
    const RobotType robot_type_;

    int run_cnt_ = 0;
    double _dt = 0.001, startTime;
    TimeTool set_timer{};

    std::shared_ptr<UserCommandInterface> uc_ptr_;
    std::shared_ptr<RobotInterface> ri_ptr_;
    std::shared_ptr<ControlParameters> cp_ptr_;
    std::shared_ptr<SafeController> sc_ptr_;

    std::shared_ptr<StateBase> current_controller_;
    StateName current_state_name_, next_state_name_;

    std::thread run_thread_;
};
