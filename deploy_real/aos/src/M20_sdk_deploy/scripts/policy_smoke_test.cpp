#include "m20_policy_runner.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: policy_smoke_test POLICY.onnx" << std::endl;
        return 2;
    }
    try {
        M20PolicyRunner runner("smoke_test", argv[1]);
        runner.OnEnter();
        RobotBasicState state;
        state.base_rot_mat.setIdentity();
        state.lidar_observation = VecXf::Zero(runner.GetLidarObservationDim());
        if (runner.GetLidarObservationDim() == 2010) {
            // Five V7 frames: max-range scan, fully valid, fresh.
            for (int frame = 0; frame < 5; ++frame) {
                state.lidar_observation.segment(frame * 402, 400).setOnes();
                state.lidar_observation(frame * 402 + 400) = 1.0f;
                state.lidar_observation(frame * 402 + 401) = 0.0f;
            }
        }
        state.lidar_valid = true;
        state.lidar_age_seconds = 0.0f;
        state.depth_observation = VecXf::Ones(runner.GetDepthObservationDim());
        if (runner.GetDepthObservationDim() > 0) {
            // Three max-range normalized depth frames, fully valid apart from
            // the fixed centered chassis mask, and fresh.
            const int status_offset = state.depth_observation.size() - 2;
            state.depth_observation(status_offset) = 0.953125f;
            state.depth_observation(status_offset + 1) = 0.0f;
        }
        state.depth_valid = true;
        state.depth_age_seconds = 0.0f;
        state.v11_observation = VecXf::Zero(runner.GetV11ObservationDim());
        const char* feature_contract = std::getenv("M20_V11_FEATURE_CONTRACT");
        const bool signed_edges = feature_contract != nullptr &&
            std::string(feature_contract) == m20::v11::kSignedFeatureContract;
        if (runner.GetV11ObservationDim() == 6) {
            state.v11_observation << 1.0f, signed_edges ? -0.17f : 0.10f, 0.30f,
                                     1.0f, signed_edges ? -0.17f : 0.10f, 0.60f;
        }
        state.v11_valid = true;
        state.v11_age_seconds = 0.0f;
        UserCommand command{};
        command.forward_vel_scale = 0.2f;
        VecXf default_position(16);
        for (int i=0; i<16; ++i) default_position(i)=m20::trained::default_robot[i];
        for (int step = 0; step < 3; ++step) {
            const RobotAction action = runner.getRobotAction(state, command);
            if (!action.goal_joint_pos.allFinite() || !action.goal_joint_vel.allFinite()) {
                std::cerr << "Non-finite action at step " << step << std::endl;
                return 1;
            }
            if (signed_edges && action.goal_joint_pos.isApprox(default_position, 1.0e-6f) &&
                action.goal_joint_vel.isZero(1.0e-6f)) {
                std::cerr << "Signed descending-edge observation incorrectly triggered safe hold"
                          << std::endl;
                return 1;
            }
            std::cout << "step=" << step
                      << " position_norm=" << action.goal_joint_pos.norm()
                      << " velocity_norm=" << action.goal_joint_vel.norm() << std::endl;
        }
        if (runner.GetLidarObservationDim() == 2010) {
            state.lidar_observation(2009) = 0.6f;
            const RobotAction stale_action = runner.getRobotAction(state, command);
            if (!stale_action.goal_joint_pos.isApprox(default_position, 1.0e-6f) ||
                !stale_action.goal_joint_vel.isZero(1.0e-6f)) {
                std::cerr << "Stale-lidar safe hold check failed" << std::endl;
                return 1;
            }
            std::cout << "stale_lidar_safe_hold=PASS" << std::endl;
        }
        if (runner.GetDepthObservationDim() > 0) {
            state.depth_observation(state.depth_observation.size() - 1) = 0.6f;
            const RobotAction stale_action = runner.getRobotAction(state, command);
            if (!stale_action.goal_joint_pos.isApprox(default_position, 1.0e-6f) ||
                !stale_action.goal_joint_vel.isZero(1.0e-6f)) {
                std::cerr << "Stale-depth safe hold check failed" << std::endl;
                return 1;
            }
            std::cout << "stale_depth_safe_hold=PASS" << std::endl;
        }
        if (runner.GetV11ObservationDim() == 6) {
            state.v11_valid = false;
            const RobotAction stale_action = runner.getRobotAction(state, command);
            if (!stale_action.kp.isZero(1.0e-6f) ||
                !stale_action.goal_joint_pos.isZero(1.0e-6f) ||
                !stale_action.goal_joint_vel.isZero(1.0e-6f) ||
                !stale_action.tau_ff.isZero(1.0e-6f) ||
                (stale_action.kd.array() <= 0.0f).any()) {
                std::cerr << "Missing-V11 interim damping check failed" << std::endl;
                return 1;
            }
            std::cout << "missing_v11_interim_damping=PASS" << std::endl;
        }
    } catch (const std::exception& error) {
        std::cerr << "Policy smoke test failed: " << error.what() << std::endl;
        return 1;
    }
    return 0;
}
