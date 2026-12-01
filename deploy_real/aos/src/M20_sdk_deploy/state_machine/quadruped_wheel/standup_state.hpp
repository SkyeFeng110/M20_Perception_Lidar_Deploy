/**
 * @file standup_state.hpp
 * @brief from sit state to stand state
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once
#include "stand_motion_guard.hpp"

#include "state_base.h"
#include "trained_execution_contract.hpp"

namespace qw{
class StandUpState : public StateBase{
private:
    VecXf init_joint_pos_, init_joint_vel_, current_joint_pos_, current_joint_vel_;
    double time_stamp_record_, run_time_;
    VecXf pre_joint_pos_, policy_default_joint_pos_, kp_, kd_;
    MatXf joint_cmd_;
    double stand_duration_ = 2.;

    const float init_hipx_pos_ = Deg2Rad(0.);
    const float set_wheel_kd_ = 1.;
    const float standup_kp_scale_ = 0.5;
    const float min_stand_duration_ = 2.5;
    bool motion_ack_failed_ = false;  // Latched until this controller process exits.

    void GetRobotJointValue(){
        current_joint_pos_ = ri_ptr_->GetJointPosition();
        current_joint_vel_ = ri_ptr_->GetJointVelocity();
        run_time_ = ri_ptr_->GetInterfaceTimeStamp();
    }

    void RecordJointData(){
        init_joint_pos_ = current_joint_pos_;
        init_joint_vel_ = current_joint_vel_;
        time_stamp_record_ = run_time_;
    }

    float GetHipYPosByHeight(float h){
        float l1 = cp_ptr_->thigh_len_;
        float l2 = cp_ptr_->shank_len_;
        float default_pos = (cp_ptr_->fl_joint_lower_(1)+cp_ptr_->fl_joint_upper_(1)) / 2.;
        if(fabs(h) >= l1 + l2) {
            std::cerr << "error height input" << std::endl;
            return 0;
        }
        float theta = -acos((l1*l1+h*h-l2*l2)/(2.*h*l1));
        theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(1), cp_ptr_->fl_joint_upper_(1));
        return theta;
    }

    float GetKneePosByHeight(float h){
        float l1 = cp_ptr_->thigh_len_;
        float l2 = cp_ptr_->shank_len_;
        float default_pos = (cp_ptr_->fl_joint_lower_(2)+cp_ptr_->fl_joint_upper_(2)) / 2.;
        if(fabs(h) >= l1 + l2) {
            std::cerr << "error height input" << std::endl;
            return 0;
        }
        float theta = M_PI-acos((l1*l1+l2*l2-h*h)/(2*l1*l2));
        theta = LimitNumber(theta, cp_ptr_->fl_joint_lower_(2), cp_ptr_->fl_joint_upper_(2));
        return theta;
    }

public:
    StandUpState(const RobotName& robot_name, const std::string& state_name, 
        std::shared_ptr<ControllerData> data_ptr):StateBase(robot_name, state_name, data_ptr){
            pre_joint_pos_ = Vec4f(init_hipx_pos_, GetHipYPosByHeight(cp_ptr_->pre_height_), GetKneePosByHeight(cp_ptr_->pre_height_), 0).replicate(4, 1);
            pre_joint_pos_(4) = -init_hipx_pos_; pre_joint_pos_(12) = -init_hipx_pos_;
            // 后髋膝取反
            pre_joint_pos_(9) = -pre_joint_pos_(9);
            pre_joint_pos_(10) = -pre_joint_pos_(10);
            pre_joint_pos_(13) = -pre_joint_pos_(13);
            pre_joint_pos_(14) = -pre_joint_pos_(14);

            policy_default_joint_pos_.resize(16);
            for (int i=0; i<16; ++i) policy_default_joint_pos_(i)=m20::trained::default_robot[i];

            Vec4f one_leg_kp, one_leg_kd;
            one_leg_kp << cp_ptr_->swing_leg_kp_ * standup_kp_scale_, 0;
            one_leg_kd << Vec3f(5., 5., 5.), 0;
            kp_ = one_leg_kp.replicate(4, 1);
            kd_ = one_leg_kd.replicate(4, 1);
            joint_cmd_ = MatXf::Zero(16, 5);
            joint_cmd_.col(0) = kp_;
            joint_cmd_.col(2) = kd_;
            stand_duration_ = cp_ptr_->stand_duration_;
            if (stand_duration_ < min_stand_duration_) {
                stand_duration_ = min_stand_duration_;
            }
        }
    ~StandUpState(){}

    virtual void OnEnter() {
        GetRobotJointValue();
        RecordJointData();
        StateBase::msfb_.UpdateCurrentState(RobotMotionState::StandingUp);
        if (motion_ack_failed_) {
            uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::JointDamping);
        }
    };
    virtual void OnExit() {
    }
    virtual void Run() {
        GetRobotJointValue();
        if (motion_ack_failed_) {
            uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::JointDamping);
            return;
        }
        VecXf planning_joint_pos(current_joint_pos_.rows());
        VecXf planning_joint_vel(current_joint_pos_.rows());
        if(run_time_ - time_stamp_record_ <= stand_duration_){
            for(int i=0;i<current_joint_pos_.rows();++i){
                planning_joint_pos(i) = GetCubicSplinePos(init_joint_pos_(i), init_joint_vel_(i), pre_joint_pos_(i), 0, 
                                                run_time_ - time_stamp_record_, stand_duration_);
                planning_joint_vel(i) = GetCubicSplineVel(init_joint_pos_(i), init_joint_vel_(i), pre_joint_pos_(i), 0, 
                                                run_time_ - time_stamp_record_, stand_duration_);
                if(i%4==3){
                    kd_(i) = 0;
                }
            }
            
        }else{
            double new_time = run_time_ - time_stamp_record_ - stand_duration_;
            for(int i=0;i<current_joint_pos_.rows();++i){
                planning_joint_pos(i) = GetCubicSplinePos(pre_joint_pos_(i), 0, policy_default_joint_pos_(i), 0,
                                                new_time, stand_duration_);
                planning_joint_vel(i) = GetCubicSplineVel(pre_joint_pos_(i), 0, policy_default_joint_pos_(i), 0,
                                                new_time, stand_duration_);
                if(i%4==3){
                    kd_(i) = set_wheel_kd_;
                }
            }
        }

        joint_cmd_.col(1) = planning_joint_pos;
        joint_cmd_.col(3) = planning_joint_vel;
        joint_cmd_.col(2) = kd_;
        float commanded_travel = 0.0f;
        float measured_travel = 0.0f;
        for (int i = 0; i < current_joint_pos_.rows(); ++i) {
            if (i % 4 == 3) continue;  // Wheel encoders do not confirm leg motion.
            commanded_travel = std::max(commanded_travel,
                                        std::abs(planning_joint_pos(i) - init_joint_pos_(i)));
            measured_travel = std::max(measured_travel,
                                       std::abs(current_joint_pos_(i) - init_joint_pos_(i)));
        }
        if (m20::StandMotionUnacknowledged(run_time_ - time_stamp_record_,
                                           stand_duration_, commanded_travel,
                                           measured_travel)) {
            motion_ack_failed_ = true;
            uc_ptr_->GetUserCommand()->target_mode = uint8_t(RobotMotionState::JointDamping);
            std::cerr << "[SAFETY] Stand motion not acknowledged by joint feedback; "
                         "requesting damping and latching stand lockout."
                      << std::endl;
            return;
        }
        ri_ptr_->SetJointCommand(joint_cmd_);
    }
    virtual bool LoseControlJudge() {
        if(uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::JointDamping)) return true;
        return false;
    }
    virtual StateName GetNextStateName() {
        if(uc_ptr_->GetUserCommand()->safe_control_mode!=0) return StateName::kJointDamping;
        if(run_time_ - time_stamp_record_ <= 2.*stand_duration_){
            return StateName::kStandUp;
        }else{
            if(uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::RLControlMode)){
                return StateName::kRLControl;
            }else if(uc_ptr_->GetUserCommand()->target_mode == uint8_t(RobotMotionState::LieDown)){
                return StateName::kLieDown;
            }
        }
        return StateName::kStandUp;
    }
};

};
