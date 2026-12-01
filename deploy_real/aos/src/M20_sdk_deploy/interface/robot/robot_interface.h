/**
 * @file robot_interface.h
 * @brief this file is for applying robot's control interface
 * @author DeepRobotics
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */
#pragma once

#include "common_types.h"
#include <atomic>
#include "rclcpp/rclcpp.hpp"
using namespace types;

namespace interface{
const int BATTERY_DATA_SIZE=8;
struct V11ObservationSnapshot {
    VecXf observation;
    bool valid = false;
    float age_seconds = std::numeric_limits<float>::infinity();
    double steady_deadline_seconds = 0;
    std::string reason = "unreported";
    m20::v11::SourceIdentity source{};
    m20::v11::ObservationLease lease{};
    bool flat_scan_available=false, flat_terrain=false;
};
inline void CopyV11Observation(RobotBasicState& state, const V11ObservationSnapshot& snapshot) {
    state.v11_flat_scan_available = snapshot.flat_scan_available;
    state.v11_flat_terrain = snapshot.flat_terrain;
    state.v11_source = snapshot.source;
    state.v11_observation = snapshot.observation;
    state.v11_valid = snapshot.valid;
    state.v11_age_seconds = snapshot.age_seconds;
    state.v11_steady_deadline_seconds = snapshot.steady_deadline_seconds;
    state.v11_lease = snapshot.lease;
}

class RobotInterface{
private:
    /* data */
public:
    /**
     * @brief Construct a new Robot Interface object
     * @param  robot_name       robot name
     * @param  dof_num          The number of degrees of freedom of the robot.
     */
    RobotInterface(const std::string& robot_name, int dof_num):robot_name_(robot_name), dof_num_(dof_num){
        start_flag_ = true;
        joint_cmd_ = Eigen::Matrix<float, Eigen::Dynamic, 5>::Zero(dof_num_, 5);
        node_ = std::make_shared<rclcpp::Node>("rl_deploy");

    }
    virtual ~RobotInterface(){};

    std::string robot_name_;
    const int dof_num_;
    Eigen::Matrix<float, Eigen::Dynamic, 5> joint_cmd_;
    std::atomic<bool> start_flag_;
    rclcpp::Node::SharedPtr node_;

    rclcpp::Node::SharedPtr get_node() {
        return node_;
    }
    /**
     * @brief Start to get robot's state and send control command
     */
    virtual void Start() = 0;

    /**
     * @brief Stop to control the robot
     */
    virtual void Stop() = 0;

    /**
     * @brief Get the time stamp of the robot
     * @return double        time stamp
     */
    virtual double GetInterfaceTimeStamp() = 0;

    /**
     * @brief Get the joint position of the robot
     * @return VecXf        joint position vector
     */
    virtual VecXf GetJointPosition() = 0;

    /**
     * @brief Get the joint velocity of the robot
     * @return VecXf        joint velocity vector
     */
    virtual VecXf GetJointVelocity() = 0;

    /**
     * @brief Get the joint torque of the robot
     * @return VecXf        joint torque vector
     */
    virtual VecXf GetJointTorque() = 0;

    /**
     * @brief Get the roll-pitch-yaw angle of the robot base
     * @return Vec3f        roll-pitch-yaw(unit rad)
     */
    virtual Vec3f GetImuRpy() = 0;

    /**
     * @brief Get the accleration of the robot base
     * @return Vec3f        accleration(unit m*s^-2)
     */
    virtual Vec3f GetImuAcc() = 0;

    /**
     * @brief Get the angular velocity of robot base
     * @return Vec3f        angular velocity in body coordinate(unit rad/s)
     */
    virtual Vec3f GetImuOmega() = 0;

    /**
     * @brief Set the joint command in standard form
     *                  torque = kp * (qDes - q) + kd * (vDes - v) + tff
     * @param  input       a dof_num*5 matrix and each column represent kp, goal_angle_pos, kd, goal_vel, torque_feedforward
     */
    virtual void SetJointCommand(Eigen::Matrix<float, Eigen::Dynamic, 5> input) = 0;

    virtual m20::v11::CommitResult SetPolicyJointCommand(
            Eigen::Matrix<float, Eigen::Dynamic, 5> input,
            const m20::v11::CommitRequest& request) {
        m20::v11::CommitResult result;
        result.admitted_fault_generation = request.admitted_fault_generation;
        const auto latest = ReadV11Observation();
        result.guard_mono_s = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        result.store_revision = latest.lease.store_revision;
        result.fault_generation = latest.lease.fault_generation;
        // Schema 2 requires an implementation sharing the source-update lock.
        if (request.selected.wire_schema == 2) return result;
        result.status = m20::v11::ClassifyLease(request.selected, request.content_deadline_s,
                                               request.observation_valid, result.guard_mono_s);
        if (!input.allFinite() || !latest.valid) result.status = m20::v11::LeaseStatus::Fault;
        if (result.status == m20::v11::LeaseStatus::Ready) {
            SetJointCommand(input); result.committed = true;
        }
        return result;
    }

    virtual MatXf GetJointCommand(){
        return joint_cmd_;
    }

    /**
     * @brief Get the contact force if robot have any force sensor
     * @return VecXf        force vector
     */
    virtual VecXf GetContactForce() = 0;

    /** Flattened lidar history prepared by the simulator/sensor bridge. */
    virtual VecXf GetLidarObservation() {
        return VecXf();
    }

    virtual bool IsLidarObservationValid() {
        return false;
    }

    /** Age of the last lidar observation received by the deploy process. */
    virtual float GetLidarObservationAgeSeconds() {
        return std::numeric_limits<float>::infinity();
    }

    /** Flattened depth history and status prepared by the depth bridge. */
    virtual VecXf GetDepthObservation() {
        return VecXf();
    }

    virtual bool IsDepthObservationValid() {
        return false;
    }

    /** Age of the last depth observation received by the deploy process. */
    virtual float GetDepthObservationAgeSeconds() {
        return std::numeric_limits<float>::infinity();
    }

    /** V11 two-riser feature [B1,H1,D1,B2,H2,D2]. */
    virtual VecXf GetV11Observation() {
        return VecXf();
    }

    virtual bool IsV11ObservationValid() {
        return false;
    }

    virtual float GetV11ObservationAgeSeconds() {
        return std::numeric_limits<float>::infinity();
    }

    virtual V11ObservationSnapshot ReadV11Observation() {
        return {GetV11Observation(), IsV11ObservationValid(), GetV11ObservationAgeSeconds()};
    }

    virtual void ResetV11Observation() {}


    /**
     * @brief Get the motor temperture 
     * @return VecXf        motor temperture
     */
    virtual VecXf GetMotorTemperture(){
        return 30.*VecXf::Ones(dof_num_);
    }

    /**
     * @brief Get the driver temperture 
     * @return VecXf        driver temperture
     */
    virtual VecXf GetDriverTemperture(){
        return VecXf::Zero(dof_num_);
    }

    /**
     * @brief Get the Battery Data
     * @return std::vector<uint16_t> level(0~100), voltage(mV), current(mA), cycles, temperture*4(C) 
     */
    virtual std::vector<uint16_t> GetBatteryData(){
        return std::vector<uint16_t>(BATTERY_DATA_SIZE, 0);
    }

    /**
     * @brief Get the Imu Timestamp 
     * @return float 
     */
    virtual double GetImuTimestamp(){
        return 0.;
    }

    /**
     * @brief Get the Driver Status Word 
     * @return std::vector<uint16_t> 
     */
    virtual std::vector<uint16_t> GetDriverStatusWord(){
        return std::vector<uint16_t>(dof_num_, 1);
    }

    /**
     * @brief Get the Joint Data ID object
     * @return std::vector<uint16_t> 
     */
    virtual std::vector<uint16_t> GetJointDataID(){
        return std::vector<uint16_t>(dof_num_, 0);
    }

    virtual void RefreshRobotData(){
    }
};


};
