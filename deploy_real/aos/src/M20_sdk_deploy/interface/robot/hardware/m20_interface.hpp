#pragma once

#include "robot_interface.h"
#include "dds_interface.hpp"

class M20Interface : public DdsInterface {
protected:
    void ResetPositionOffset() {
        this->SetJointCommand(MatXf::Zero(dof_num_, 5));

        VecXf current_joint_pos = this->GetJointPosition();
        const double initial_joint_stamp = this->GetInterfaceTimeStamp();
        const auto deadline = std::chrono::steady_clock::now() +
            std::chrono::seconds(2);
        bool received_fresh_joint_state = false;
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
            rclcpp::spin_some(this->get_node());
            current_joint_pos = this->GetJointPosition();
            const double current_joint_stamp = this->GetInterfaceTimeStamp();
            if (current_joint_stamp > 0.0 &&
                current_joint_stamp != initial_joint_stamp &&
                current_joint_pos.allFinite()) {
                received_fresh_joint_state = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if (!received_fresh_joint_state) {
            throw std::runtime_error(
                "no fresh finite joint state received after reset command");
        }
        std::cout << "Fresh joint state received after reset command." << std::endl;

        for (int i = 1; i < dof_num_; i += 4) {
            if (current_joint_pos(i) < -140. / 180. * M_PI) {
                pos_offset_[i] = pos_offset_[i] + 360.;
                std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
            } else if (current_joint_pos(i) > 140. / 180. * M_PI) {
                pos_offset_[i] = pos_offset_[i] - 360.;
                std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
            }
        }
        for (int i = 2; i < dof_num_; i += 4) {
            if (current_joint_pos(i) < -164. / 180. * M_PI) {
                pos_offset_[i] = pos_offset_[i] + 360.;
                std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
            } else if (current_joint_pos(i) > 164. / 180. * M_PI) {
                pos_offset_[i] = pos_offset_[i] - 360.;
                std::cout << "joint " << i << " offset is changed to " << pos_offset_[i] << "\n";
            }
        }
        for (int i = 0; i < dof_num_; ++i) {
            joint_config_[i].dir = joint_dir_[i];
            joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
        }
    }

public:
    rmw_gid_t GetCommandPublisherGidForDiagnostics() const {
        return joint_cmd_pub_->get_gid();
    }
    M20Interface(const std::string &robot_name) : DdsInterface(robot_name, 16) {
        battery_data_.resize(2 * BATTERY_DATA_SIZE);

        float init_pos_offset[16] = {-25, -131, 160, 0.,
                                     25, -131, 160, 0,
                                     -25, 131, -160, 0,
                                     25, 131, -160, 0};
        float joint_dir[16] = {1, 1, -1, 1,
                               1, -1, 1, -1,
                               -1, 1, -1, 1.,
                               -1, -1, 1, -1};
        for (int i = 0; i < dof_num_; ++i) {
            pos_offset_[i] = init_pos_offset[i];
            joint_dir_[i] = joint_dir[i];
            data_updated_[i] = false;
            joint_config_[i].dir = joint_dir_[i];
            joint_config_[i].offset = Deg2Rad(pos_offset_[i]);
        }
    }

    ~M20Interface() {
    }

    virtual void Start() {
        // Do not publish the offset-initialization command until both state
        // streams have remained fresh.  The external preflight checks the same
        // condition, and this closes the race between preflight and startup.
        WaitForStableRobotState();
        time_stamp_ = GetTimestampMs();
        ResetPositionOffset();
    }

    virtual void Stop() {
        MatXf damping_cmd = MatXf::Zero(dof_num_, 5);
        for (int i = 0; i < dof_num_; ++i) {
            damping_cmd(i, 2) = (i % 4 == 3) ? 1.0f : 2.0f;
        }
        std::cout << "[M20Interface] Stop: publishing joint damping command" << std::endl;
        for (int i = 0; i < 20; ++i) {
            SetJointCommand(damping_cmd);
            usleep(10 * 1000);
        }
    }

protected:
    drdds::msg::JointsDataCmd MakeJointCommand(const MatXf& input) override {
        auto msg=DdsInterface::MakeJointCommand(input);
        for(int i=3;i<dof_num_;i+=4)msg.data.joints_data[i].kp=0;
        return msg;
    }
};
