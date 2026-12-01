/**
 * @file motion_state_feedback.hpp
 * @brief motion state feedback 
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once
#include <atomic>
#include "common_types.h"

class MotionStateFeedback
{
private:
    std::atomic<uint8_t> current_state_{0};
    std::atomic<uint8_t> current_gait_{0};
    std::atomic<uint8_t> last_state_{0};
    std::atomic<uint8_t> last_gait_{0};

    Vec3f current_vel_;
    Vec3f cmd_vel_;
    Vec3f max_vel_;

    union{
        struct{
            uint32_t joint_pos_limit : 1;
            uint32_t posture_limit : 1;
            uint32_t reserved : 30;
        }error_code_bit_;
        uint32_t error_code_;
    };
public:
    MotionStateFeedback(/* args */)
        : current_vel_(Vec3f::Zero()), cmd_vel_(Vec3f::Zero()),
          max_vel_(Vec3f::Zero()) {
        error_code_ = 0;
        std::cout << "Motion State Feedback" << std::endl;
    }
    ~MotionStateFeedback(){

    }

    void UpdateCurrentState(int state){
        const uint8_t current = current_state_.load(std::memory_order_acquire);
        if(uint8_t(state) != current){
            last_state_.store(current, std::memory_order_release);
            current_state_.store(uint8_t(state), std::memory_order_release);
        }
    }

    void UpdateCurrentGait(uint8_t gait){
        const uint8_t current = current_gait_.load(std::memory_order_acquire);
        if(gait != current){
            last_gait_.store(current, std::memory_order_release);
            current_gait_.store(gait, std::memory_order_release);
        }
    }

    void ClearMotionError(){error_code_ = 0;}
    void SetJointPosLimitError(){
        error_code_bit_.joint_pos_limit = 1;
    }
    void SetPostureLimitError(){
        error_code_bit_.posture_limit = 1;
    }

    inline uint8_t GetCurrentState(){return current_state_.load(std::memory_order_acquire);}
    inline uint8_t GetCurrentGait(){return current_gait_.load(std::memory_order_acquire);}
    inline uint8_t GetLastState(){return last_state_.load(std::memory_order_acquire);}
    inline uint8_t GetLastGait(){return last_gait_.load(std::memory_order_acquire);}
};
