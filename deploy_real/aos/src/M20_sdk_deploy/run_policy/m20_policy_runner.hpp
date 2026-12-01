/**
 * @file m20_policy_runner.hpp
 * @brief m20_policy_runner
 * @author Bo (Percy) Peng
 * @version 1.0
 * @date 2025-11-07
 * 
 * @copyright Copyright (c) 2025  DeepRobotics
 * 
 */

#pragma once
#define PI 3.14159265358979323846

#include "policy_runner_base.hpp"
#include "v11_riser_extractor.hpp"
#include "policy_alignment_trace.hpp"
#include "trained_model_contract.hpp"
#include "m20_flat_reach70395.hpp"
#include <ctime>
#include <array>
#include <cmath>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <utility>
#ifdef M20_FSM_NO_MOTOR_TEST
#include <functional>
#endif
#include <onnxruntime_cxx_api.h>
#include <onnxruntime_c_api.h>
#ifdef M20_HAS_REALSENSE2
#include "realsense_depth_source.hpp"
#endif

class M20PolicyRunner : public PolicyRunnerBase {
private:
    VecXf kp_, kd_;
    VecXf dof_default_eigen_policy, dof_default_eigen_robot;
    Vec3f max_cmd_vel_, gravity_direction = Vec3f(0., 0., -1.);
    VecXf dof_pos_default_;
    timespec system_time;

    const int motor_num = 16;
    static constexpr int proprioception_dim = 57;
    static constexpr int lidar_v7_observation_dim = 2010;
    static constexpr int lidar_v7_frame_dim = 402;
    static constexpr int depth_history_length = 3;
    static constexpr int depth_height = 48;
    static constexpr int depth_width = 64;
    static constexpr int depth_tensor_dim = depth_history_length * depth_height * depth_width;
    static constexpr int depth_status_dim = 2;
    static constexpr int depth_message_dim = depth_tensor_dim + depth_status_dim;
    static constexpr int depth_actor_observation_dim = proprioception_dim + depth_status_dim;
    static constexpr int v11_feature_dim = 6;
    static constexpr int v11_actor_observation_dim = proprioception_dim + v11_feature_dim;
    static constexpr float perceptive_stop_age = 0.5f;  // 0.25 s when status_max_age is 0.5 s
    static constexpr float zero_command_wheel_stop_threshold = 0.08f;

    enum class ObservationMode {
        kFlat,
        kDepthDualInput,
        kV11TwoRiser,
    };

    ObservationMode observation_mode_ = ObservationMode::kFlat;
    m20::v11::FeatureMode v11_feature_mode_ = m20::v11::FeatureMode::PositiveRisers;
    int observation_dim_ = proprioception_dim;
    int lidar_observation_dim_ = 0;
    const int action_dim = 16;
    float agent_timestep = 0.02;
    float current_time;
    bool is_fallen = true;

    VecXf joint_pos_rl = VecXf(action_dim);// in rl squenece
    VecXf joint_vel_rl = VecXf(action_dim);
    
    const std::string policy_path_;

    float omega_scale_ = 0.25;
    float dof_vel_scale_ = 0.05;
    VecXf imu_w_eigen, base_acc_eigen, motor_p_eigen, motor_v_eigen,
          current_action_eigen, last_action_eigen, current_observation_, projected_gravity,
          tmp_action_eigen, depth_input_;

    RobotAction robot_action;
    VecXf history_before_attempt_;
    bool history_pending_ = false;
    m20::v11::LeaseStatus attempt_status_ = m20::v11::LeaseStatus::Fault;
    std::uint64_t alignment_inference_id_=0, policy_episode_=0;
    bool alignment_observation_built_=false,alignment_inferred_=false,alignment_ready_=false;
    std::array<float,16> alignment_raw_action_{};
    double alignment_infer_start_=0,alignment_infer_end_=0;
    std::vector<std::string> robot_order = {
        "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint", "fl_wheel_joint",
        "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint", "fr_wheel_joint",
        "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint", "hl_wheel_joint",
        "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint", "hr_wheel_joint"};


    std::vector<std::string> policy_order = {
        "fl_hipx_joint", "fl_hipy_joint", "fl_knee_joint",
        "fr_hipx_joint", "fr_hipy_joint", "fr_knee_joint",
        "hl_hipx_joint", "hl_hipy_joint", "hl_knee_joint",
        "hr_hipx_joint", "hr_hipy_joint", "hr_knee_joint",
        "fl_wheel_joint", "fr_wheel_joint", "hl_wheel_joint", "hr_wheel_joint",
    };


    std::vector<float> action_scale_robot = {0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5,
                                             0.125, 0.25, 0.25, 5};


    Ort::SessionOptions session_options_;
    Ort::Session session_{nullptr};
    
    Ort::Env env_;
    std::vector<int> robot2policy_idx, policy2robot_idx;

    const char* flat_input_names_[1] = {"obs"};
    const char* depth_input_names_[2] = {"obs", "depth"};
    const char* output_names_[1] = {"actions"};
    VecXf command;
    Ort::MemoryInfo memory_info{nullptr};
    std::array<int64_t, 2> input_observation_shape_ = {1, proprioception_dim};
    const std::array<int64_t, 4> input_depth_shape_ = {
        1, depth_history_length, depth_height, depth_width};
    bool warned_missing_perception_ = false;
    bool warned_invalid_observation_ = false;
    bool warned_invalid_action_ = false;
    bool debug_policy_io_ = false;
    bool zero_command_wheel_stop_ = true;
    int debug_policy_io_count_ = 0;
    bool use_direct_realsense_ = false;
#ifdef M20_HAS_REALSENSE2
    std::unique_ptr<RealSenseDepthSource> realsense_depth_source_;
#endif
    
    float time_step = 0.;
    int stop_count = 1000;

    bool IsV11ObservationDeployable(const VecXf& observation) const {
        if (observation.size() != v11_feature_dim) {
            return false;
        }
        m20::v11::Feature feature{};
        std::copy_n(observation.data(), v11_feature_dim, feature.begin());
        return m20::v11::IsValidFeature(feature, v11_feature_mode_);
    }

    RobotAction InterimV11DampingAction() const {
        RobotAction action = robot_action;
        action.kp.setZero();
        action.kd = Vec4f(2.0f, 2.0f, 2.0f, 1.0f).replicate(4, 1);
        action.goal_joint_pos.setZero();
        action.goal_joint_vel.setZero();
        action.tau_ff.setZero();
        return action;
    }

public:
    M20PolicyRunner(const std::string &policy_name, const std::string &policy_path) :
            PolicyRunnerBase(policy_name), policy_path_(policy_path),env_(ORT_LOGGING_LEVEL_WARNING, "M20PolicyRunner"),
            session_options_{},
            session_{nullptr},
            memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {

        dof_default_eigen_policy.setZero(action_dim);
        dof_default_eigen_robot.setZero(action_dim);
        for (int i=0; i<action_dim; ++i) {
            dof_default_eigen_policy(i)=m20::trained::default_policy[i];
            dof_default_eigen_robot(i)=m20::trained::default_robot[i];
        }
        SetDecimation(4);
        session_options_.SetIntraOpNumThreads(4);
        session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
        
        if (access(policy_path_.c_str(), F_OK) != 0) {
            std::cerr << "Model file not found: " << policy_path_ << std::endl;
            throw std::runtime_error("Model file missing");
            }

        // 加载模型
        session_ = Ort::Session(env_, policy_path_.c_str(), session_options_);
        Ort::AllocatorWithDefaultOptions allocator;
        const size_t input_count = session_.GetInputCount();
        std::unordered_map<std::string, size_t> input_indices;
        for (size_t index = 0; index < input_count; ++index) {
            auto input_name = session_.GetInputNameAllocated(index, allocator);
            input_indices.emplace(input_name.get(), index);
        }
        if (input_count == 1 && input_indices.count("obs") == 1) {
            const auto input_shape = session_.GetInputTypeInfo(input_indices.at("obs"))
                                         .GetTensorTypeAndShapeInfo().GetShape();
            if (input_shape.size() != 2 || (input_shape[0] != 1 && input_shape[0] != -1) ||
                input_shape[1] < proprioception_dim) {
                throw std::runtime_error(
                    "M20 flat policy input 'obs' must be [1, N] or [dynamic_batch, N] "
                    "with static N >= 57");
            }
            observation_dim_ = static_cast<int>(input_shape[1]);
            if (observation_dim_ == v11_actor_observation_dim) {
                observation_mode_ = ObservationMode::kV11TwoRiser;
                lidar_observation_dim_ = 0;
                std::cout << "Policy input: [1, 63], V11 two-riser features: 6" << std::endl;
            } else {
                lidar_observation_dim_ = observation_dim_ - proprioception_dim;
                std::cout << "Policy input: [1, " << observation_dim_ << "], proprioception: "
                          << proprioception_dim << ", lidar: " << lidar_observation_dim_ << std::endl;
            }
            input_observation_shape_ = {1, observation_dim_};
        } else if (input_count == 2 && input_indices.count("obs") == 1 &&
                   input_indices.count("depth") == 1) {
            const auto obs_shape = session_.GetInputTypeInfo(input_indices.at("obs"))
                                       .GetTensorTypeAndShapeInfo().GetShape();
            const auto depth_shape = session_.GetInputTypeInfo(input_indices.at("depth"))
                                         .GetTensorTypeAndShapeInfo().GetShape();
            if (obs_shape.size() != 2 || (obs_shape[0] != 1 && obs_shape[0] != -1) ||
                obs_shape[1] != depth_actor_observation_dim) {
                throw std::runtime_error("Depth policy input 'obs' must be [batch, 59]");
            }
            if (depth_shape.size() != 4 || (depth_shape[0] != 1 && depth_shape[0] != -1) ||
                depth_shape[1] != depth_history_length || depth_shape[2] != depth_height ||
                depth_shape[3] != depth_width) {
                throw std::runtime_error("Depth V2 policy input 'depth' must be [batch, 3, 48, 64]");
            }
            observation_mode_ = ObservationMode::kDepthDualInput;
            observation_dim_ = depth_actor_observation_dim;
            lidar_observation_dim_ = 0;
            input_observation_shape_ = {1, observation_dim_};
            std::cout << "Policy inputs: obs=[1, 59], depth=[1, 3, 48, 64]; "
                         "depth message: 9218 floats" << std::endl;
        } else {
            throw std::runtime_error(
                "M20 policy must expose either one input named 'obs' or two inputs named "
                "'obs' and 'depth'");
        }
        if (observation_dim_ != static_cast<int>(m20::trained::obs_low.size()) ||
            observation_mode_ != ObservationMode::kV11TwoRiser)
            throw std::runtime_error("This release requires the 63D V11 ABI");
        {
            auto meta=session_.GetModelMetadata();
            m20::ValidateTrainedModel([&](const char* key) {
                auto value=meta.LookupCustomMetadataMapAllocated(key,allocator);
                return value == nullptr ? std::string{} : std::string(value.get());
            });
        }
        if (observation_mode_ == ObservationMode::kV11TwoRiser) {
            static constexpr const char* kLegacyContract = "v11_positive_risers_v1";
            static constexpr const char* kSignedContract = "v11_signed_edges_v2";
            static constexpr const char* kSignedRearAxleContract =
                "v11_signed_edges_rear_axle_v3";
            const char* configured_contract = std::getenv("M20_V11_FEATURE_CONTRACT");
            const std::string expected_contract =
                configured_contract == nullptr ? kLegacyContract : configured_contract;
            if (expected_contract != kLegacyContract && expected_contract != kSignedContract &&
                expected_contract != kSignedRearAxleContract) {
                throw std::runtime_error(
                    "M20_V11_FEATURE_CONTRACT must be v11_positive_risers_v1 or "
                    "v11_signed_edges_v2 or v11_signed_edges_rear_axle_v3");
            }
            v11_feature_mode_ = expected_contract == kSignedRearAxleContract
                ? m20::v11::FeatureMode::SignedEdgesRearAxle
                : (expected_contract == kSignedContract
                    ? m20::v11::FeatureMode::SignedEdges
                    : m20::v11::FeatureMode::PositiveRisers);

            auto metadata = session_.GetModelMetadata();
            auto embedded_contract = metadata.LookupCustomMetadataMapAllocated(
                "m20_feature_contract", allocator);
            if (embedded_contract != nullptr) {
                const std::string actual_contract = embedded_contract.get();
                if (actual_contract != expected_contract) {
                    throw std::runtime_error(
                        "V11 ONNX feature contract mismatch: expected " + expected_contract +
                        ", model embeds " + actual_contract);
                }
            } else if (expected_contract != kLegacyContract) {
                throw std::runtime_error(
                    "signed-edge V11 policy is missing required ONNX metadata "
                    "m20_feature_contract");
            }
            std::cout << "V11 feature contract: " << expected_contract
                      << (embedded_contract == nullptr ? " (legacy model without metadata)"
                                                       : " (verified in ONNX metadata)")
                      << std::endl;
        }
        if (session_.GetOutputCount() != 1) {
            throw std::runtime_error("M20 policy must expose exactly one output named 'actions'");
        }
        auto output_name = session_.GetOutputNameAllocated(0, allocator);
        if (std::string(output_name.get()) != "actions") {
            throw std::runtime_error("M20 policy output must be named 'actions'");
        }
        const auto output_shape = session_.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
        if (output_shape.size() != 2 || (output_shape[0] != 1 && output_shape[0] != -1) ||
            output_shape[1] != action_dim) {
            throw std::runtime_error("M20 policy output must be [1, 16] or [dynamic_batch, 16]");
        }
        if (observation_mode_ == ObservationMode::kDepthDualInput) {
            const char* source = std::getenv("M20_DEPTH_SOURCE");
            const std::string depth_source = source == nullptr ? "ros2" : source;
            if (depth_source == "realsense") {
#ifdef M20_HAS_REALSENSE2
                use_direct_realsense_ = true;
                realsense_depth_source_ = std::make_unique<RealSenseDepthSource>();
                std::cout << "Depth source: in-process librealsense2 (no depth ROS topic)"
                          << std::endl;
#else
                throw std::runtime_error(
                    "M20_DEPTH_SOURCE=realsense requested, but rl_deploy was built without "
                    "BUILD_REALSENSE_DEPTH_SOURCE=ON");
#endif
            } else if (depth_source != "ros2") {
                throw std::runtime_error(
                    "M20_DEPTH_SOURCE must be either 'realsense' or 'ros2'");
            }
        }
        kp_ = Vec4f(80, 80, 80, 0.).replicate(4, 1);
        kd_ = Vec4f(2, 2, 2, 0.6).replicate(4, 1);
        
        robot2policy_idx = generate_permutation(robot_order, policy_order);
        policy2robot_idx = generate_permutation(policy_order, robot_order);
        // for (int i = 0; i < action_dim; ++i){
        //     std::cout << "robot2policy_idx[" << i << "]: " << robot2policy_idx[i] << std::endl;
        //     std::cout << "policy2robot_idx[" << i << "]: " << policy2robot_idx[i] << std::endl;
        // }

        robot_action.kp = kp_;
        robot_action.kd = kd_;
        robot_action.tau_ff = VecXf::Zero(motor_num);
        robot_action.goal_joint_pos = VecXf::Zero(motor_num);
        robot_action.goal_joint_vel = VecXf::Zero(motor_num);


        current_observation_.setZero(observation_dim_);
        depth_input_.setZero(depth_tensor_dim);
        last_action_eigen.setZero(action_dim);
        tmp_action_eigen.setZero(action_dim);
        current_action_eigen.setZero(action_dim);
        warned_missing_perception_ = false;
        warned_invalid_observation_ = false;
        warned_invalid_action_ = false;
        const char* debug_env = std::getenv("M20_POLICY_DEBUG");
        debug_policy_io_ = debug_env != nullptr && debug_env[0] != '\0' && debug_env[0] != '0';
        const char* wheel_stop_env = std::getenv("M20_ZERO_CMD_WHEEL_STOP");
        // Supplied YAML uses plain JointVelocityAction and raw wheel history.
        if (wheel_stop_env && wheel_stop_env[0] != '0')
            throw std::runtime_error("70395 YAML does not include zero-command wheel action shaping");
        zero_command_wheel_stop_ = false;

        memory_info = Ort::MemoryInfo::CreateCpu(OrtAllocatorType::OrtArenaAllocator, OrtMemType::OrtMemTypeDefault);
    }

    ~M20PolicyRunner() override = default;

    std::vector<int> generate_permutation(
        const std::vector<std::string>& from, 
        const std::vector<std::string>& to, 
        int default_index = 0) 
    {
        std::unordered_map<std::string, int> idx_map;
        for (int i = 0; i < from.size(); ++i) {
            idx_map[from[i]] = i;
        }

        std::vector<int> perm;
        for (const auto& name : to) {
            auto it = idx_map.find(name);
            if (it != idx_map.end()) {
                perm.push_back(it->second);
            } else {
                perm.push_back(default_index);  // 如果找不到，就填默认值
            }
        }

        return perm;
    }

    void DisplayPolicyInfo(){}

    int GetObservationDim() const {
        return observation_dim_;
    }

    int GetLidarObservationDim() const {
        return lidar_observation_dim_;
    }

    int GetDepthObservationDim() const {
        return observation_mode_ == ObservationMode::kDepthDualInput ? depth_message_dim : 0;
    }

    int GetV11ObservationDim() const {
        return observation_mode_ == ObservationMode::kV11TwoRiser ? v11_feature_dim : 0;
    }

    // Offline diagnostics only; copies of the actual assembled model tensors.
    VecXf LastObservationForDiagnostics() const { return current_observation_; }
    VecXf LastRawActionForDiagnostics() const { return current_action_eigen; }
    std::uint64_t AlignmentInferenceId()const{return alignment_inference_id_;}
    m20::v11::LeaseStatus AttemptStatus() const { return attempt_status_; }
#ifdef M20_FSM_NO_MOTOR_TEST
    std::function<void(VecXf&)> AfterInferenceForDiagnostics;
#endif
    void FinalizeAction(bool committed) {
        if (history_pending_ && !committed) last_action_eigen = history_before_attempt_;
        history_pending_ = false;
    }
    void RecordAlignmentInference(const RobotBasicState&ro)const{
        auto&j=m20::alignment::Journal::global();if(!j.enabled())return;
        m20::alignment::Event e;e.kind=m20::alignment::Kind::Inference;
        e.inference_id=alignment_inference_id_;e.source=ro.v11_source;
        e.lease=ro.v11_lease;e.observation_valid=ro.v11_valid;e.policy_episode=policy_episode_;
        e.mono_s=m20::alignment::mono();e.wall_s=m20::alignment::wall();
        e.deadline_s=ro.v11_steady_deadline_seconds;
        e.observation_built=alignment_observation_built_;e.inferred=alignment_inferred_;
        e.action_ready=alignment_ready_;e.wheel_stop_enabled=zero_command_wheel_stop_;
        e.flat_scan_available=ro.v11_flat_scan_available;e.flat_terrain=ro.v11_flat_terrain;
        for(int i=0;i<16;++i){
            e.q_policy[policy2robot_idx[i]]=ro.joint_pos(i);e.qd_policy[policy2robot_idx[i]]=ro.joint_vel(i);
            e.action_scale[i]=action_scale_robot[i];e.default_pos[i]=dof_default_eigen_robot(i);
            e.policy_index_for_robot[i]=policy2robot_idx[i];
            e.command[i*5]=robot_action.kp(i);e.command[i*5+1]=robot_action.goal_joint_pos(i);
            e.command[i*5+2]=robot_action.kd(i);e.command[i*5+3]=robot_action.goal_joint_vel(i);e.command[i*5+4]=robot_action.tau_ff(i);
        }
        e.infer_start_s=alignment_infer_start_;e.infer_end_s=alignment_infer_end_;
        if(ro.v11_observation.size()==6)std::copy_n(ro.v11_observation.data(),6,e.received_6d.begin());
        if(e.observation_built)std::copy_n(current_observation_.data(),63,e.obs63.begin());
        if(e.inferred){e.raw_action=alignment_raw_action_;std::copy_n(current_action_eigen.data(),16,e.processed_action.begin());}
        m20::alignment::reason(e,attempt_status_==m20::v11::LeaseStatus::GeometryExpired?
            "geometry_expired":e.action_ready?"ready":"inference_fault");j.put(e);
    }


    static bool V11DeadlineFresh(const RobotBasicState& state) {
        const double now = std::chrono::duration<double>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        return m20::v11::ClassifyLease(state.v11_lease, state.v11_steady_deadline_seconds,
                                     state.v11_valid, now) == m20::v11::LeaseStatus::Ready;
    }

    m20::v11::LeaseStatus V11Status(const RobotBasicState& state, double now) const {
        if (observation_mode_ != ObservationMode::kV11TwoRiser)
            return m20::v11::LeaseStatus::Ready;
        if (state.v11_observation.size() != v11_feature_dim ||
            !state.v11_observation.allFinite() || !IsV11ObservationDeployable(state.v11_observation))
            return m20::v11::LeaseStatus::Fault;
        if (state.v11_lease.wire_schema == 2) {
            const bool retained = state.v11_lease.selection == m20::v11::FeatureSelection::Retained;
            if ((retained && state.v11_observation(0) != 1) ||
                (!retained && state.v11_lease.selection != m20::v11::FeatureSelection::DegradedHold && !state.v11_observation.isZero(0))) return m20::v11::LeaseStatus::Fault;
        }
        return m20::v11::ClassifyLease(state.v11_lease, state.v11_steady_deadline_seconds,
                                     state.v11_valid, now);
    }

    bool IsV11ObservationReady(const RobotBasicState& state) const {
        return observation_mode_ != ObservationMode::kV11TwoRiser ||
            (state.v11_valid && V11DeadlineFresh(state) && state.v11_observation.size() == v11_feature_dim &&
             state.v11_observation.allFinite() &&
             IsV11ObservationDeployable(state.v11_observation));
    }

    bool IsDepthPolicy() const {
        return observation_mode_ == ObservationMode::kDepthDualInput;
    }

    void OnEnter() {
        ++policy_episode_;
        history_pending_ = false;
        run_cnt_ = 0;
        cmd_vel_input_.setZero();
        last_action_eigen.setZero(action_dim);
        tmp_action_eigen.setZero(action_dim);
        motor_p_eigen.setZero(12);
        motor_v_eigen.setZero(motor_num);
        warned_missing_perception_ = false;
        warned_invalid_observation_ = false;
        warned_invalid_action_ = false;
        debug_policy_io_count_ = 0;
    }

    VecXf Onnx_infer(VecXf& current_observation){
        
        Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            memory_info,
            current_observation.data(),
            current_observation.size(),
            input_observation_shape_.data(),
            input_observation_shape_.size()
        );

        std::vector<Ort::Value> inputs;
        inputs.emplace_back(std::move(input_tensor));

        std::vector<Ort::Value> outputs;
        if (observation_mode_ == ObservationMode::kDepthDualInput) {
            Ort::Value depth_tensor = Ort::Value::CreateTensor<float>(
                memory_info,
                depth_input_.data(),
                depth_input_.size(),
                input_depth_shape_.data(),
                input_depth_shape_.size()
            );
            inputs.emplace_back(std::move(depth_tensor));
            outputs = session_.Run(
                Ort::RunOptions{nullptr}, depth_input_names_, inputs.data(), 2,
                output_names_, 1);
        } else {
            outputs = session_.Run(
                Ort::RunOptions{nullptr}, flat_input_names_, inputs.data(), 1,
                output_names_, 1);
        }

        float* action_data = outputs[0].GetTensorMutableData<float>();
        Eigen::Map<Eigen::VectorXf> action_map(action_data, action_dim);
        return VecXf(action_map);  // 返回一个Eigen向量的副本
    }

    RobotAction getRobotAction(const RobotBasicState &ro, const UserCommand &uc) {
        history_before_attempt_ = last_action_eigen;
        history_pending_ = true;
        attempt_status_ = m20::v11::LeaseStatus::Fault;
        ++alignment_inference_id_;alignment_observation_built_=alignment_inferred_=alignment_ready_=false;
        alignment_infer_start_=alignment_infer_end_=0;

        bool perception_ready = true;
        std::string perception_error;
        std::string perception_topic;
        int expected_perception_dim = 0;
        float perception_transport_age = 0.0f;
        VecXf direct_depth_observation;
        const VecXf* selected_depth_observation = &ro.depth_observation;
        bool selected_depth_valid = ro.depth_valid;
#ifdef M20_HAS_REALSENSE2
        if (observation_mode_ == ObservationMode::kDepthDualInput && use_direct_realsense_) {
            const auto snapshot = realsense_depth_source_->GetSnapshot();
            perception_transport_age = snapshot.sample_age_seconds;
            selected_depth_valid = snapshot.ready;
            if (snapshot.sample_count > 0) {
                direct_depth_observation.resize(depth_message_dim);
                std::copy(
                    snapshot.observation.begin(), snapshot.observation.end(),
                    direct_depth_observation.data());
                selected_depth_observation = &direct_depth_observation;
            }
        }
#endif
        if (observation_mode_ == ObservationMode::kV11TwoRiser) {
            const char* source = std::getenv("M20_V11_OBSERVATION_SOURCE");
            perception_topic = source && std::string(source) == "staircase"
                ? "/M20_V11_STAIRCASE_PACKET" : "/M20_V11_OBS";
            expected_perception_dim = v11_feature_dim;
            perception_transport_age = ro.v11_age_seconds;
            if (V11Status(ro, m20::alignment::mono()) == m20::v11::LeaseStatus::Fault) {
                perception_ready = false;
                perception_error = "message missing, invalid, or transport age exceeded";
            } else if (ro.v11_observation.size() != v11_feature_dim) {
                perception_ready = false;
                perception_error = "feature length mismatch";
            } else if (!ro.v11_observation.allFinite()) {
                perception_ready = false;
                perception_error = "feature contains NaN/Inf";
            } else if (!IsV11ObservationDeployable(ro.v11_observation)) {
                perception_ready = false;
                perception_error = "B/H/D feature is outside its deployable range";
            }
        } else if (observation_mode_ == ObservationMode::kDepthDualInput) {
            perception_topic = use_direct_realsense_ ?
                "in-process RealSense D435i" : "/M20_DEPTH_OBS";
            expected_perception_dim = depth_message_dim;
            if (!use_direct_realsense_) {
                perception_transport_age = ro.depth_age_seconds;
            }
            if (!selected_depth_valid) {
                perception_ready = false;
                perception_error = "frame missing, invalid, or age exceeded";
            } else if (selected_depth_observation->size() != depth_message_dim) {
                perception_ready = false;
                perception_error = "depth length mismatch";
            } else if (!selected_depth_observation->allFinite()) {
                perception_ready = false;
                perception_error = "depth contains NaN/Inf";
            } else if (selected_depth_observation->head(depth_tensor_dim).minCoeff() < -1.0001f ||
                       selected_depth_observation->head(depth_tensor_dim).maxCoeff() > 1.0001f) {
                perception_ready = false;
                perception_error = "normalized depth is outside [-1, 1]";
            } else {
                const float valid_fraction = (*selected_depth_observation)(depth_tensor_dim);
                const float normalized_age = (*selected_depth_observation)(depth_tensor_dim + 1);
                if (valid_fraction < 0.0f || valid_fraction > 1.0f ||
                    normalized_age < 0.0f || normalized_age > 1.0f) {
                    perception_ready = false;
                    perception_error = "depth status is outside [0, 1]";
                } else if (normalized_age >= perceptive_stop_age) {
                    perception_ready = false;
                    perception_error = "newest depth is stale for at least 0.25 s";
                }
            }
        } else if (lidar_observation_dim_ > 0) {
            perception_topic = "/M20_LIDAR_OBS";
            expected_perception_dim = lidar_observation_dim_;
            perception_transport_age = ro.lidar_age_seconds;
            if (!ro.lidar_valid) {
                perception_ready = false;
                perception_error = "message missing, invalid, or transport age exceeded";
            } else if (ro.lidar_observation.size() != lidar_observation_dim_) {
                perception_ready = false;
                perception_error = "message length mismatch";
            } else if (!ro.lidar_observation.allFinite()) {
                perception_ready = false;
                perception_error = "message contains NaN/Inf";
            } else if (lidar_observation_dim_ == lidar_v7_observation_dim) {
                const int newest_status = 4 * lidar_v7_frame_dim + 400;
                const float valid_fraction = ro.lidar_observation(newest_status);
                const float normalized_age = ro.lidar_observation(newest_status + 1);
                if (valid_fraction < 0.0f || valid_fraction > 1.0f ||
                    normalized_age < 0.0f || normalized_age > 1.0f) {
                    perception_ready = false;
                    perception_error = "V7 status is outside [0, 1]";
                } else if (normalized_age >= perceptive_stop_age) {
                    perception_ready = false;
                    perception_error = "V7 newest scan is stale for at least 0.25 s";
                }
            }
        }
        if (!perception_ready) {
            if (!warned_missing_perception_) {
                std::cerr << "Perceptive policy is waiting for " << perception_topic << " with "
                          << expected_perception_dim << " floats (" << perception_error
                          << ", transport age=" << perception_transport_age
                          << " s); "
                          << (observation_mode_ == ObservationMode::kV11TwoRiser
                                  ? "requesting failover, interim damping and zero wheels."
                                  : "holding the default pose and stopping wheels.")
                          << std::endl;
                warned_missing_perception_ = true;
            }
            if (observation_mode_ == ObservationMode::kV11TwoRiser)
                return InterimV11DampingAction();
            robot_action.goal_joint_pos = dof_default_eigen_robot;
            robot_action.goal_joint_vel.setZero();
            return robot_action;
        }
        warned_missing_perception_ = false;

        if (ro.joint_pos.size() != action_dim || ro.joint_vel.size() != action_dim)
            return InterimV11DampingAction();
        if (!ro.joint_pos.allFinite() || !ro.joint_vel.allFinite() ||
            !ro.base_omega.allFinite() || !ro.base_rot_mat.allFinite() ||
            !std::isfinite(uc.forward_vel_scale) || !std::isfinite(uc.side_vel_scale) ||
            !std::isfinite(uc.turnning_vel_scale)) return InterimV11DampingAction();

        Vec3f base_omgea = ro.base_omega * omega_scale_;
        Vec3f projected_gravity = ro.base_rot_mat.inverse() * gravity_direction;
        Vec3f command = Vec3f(uc.forward_vel_scale, uc.side_vel_scale, uc.turnning_vel_scale);

        for (int i = 0; i < action_dim; ++i){
            joint_pos_rl(i) = ro.joint_pos(robot2policy_idx[i]);
            joint_vel_rl(i) = ro.joint_vel(robot2policy_idx[i]) * dof_vel_scale_;
        }
        joint_pos_rl.segment(12, 4).setZero();

        joint_pos_rl -= dof_default_eigen_policy;
        int offset = 0;
        current_observation_.segment(offset, 3) = base_omgea; offset += 3;
        current_observation_.segment(offset, 3) = projected_gravity; offset += 3;
        current_observation_.segment(offset, 3) = command; offset += 3;
        current_observation_.segment(offset, action_dim) = joint_pos_rl; offset += action_dim;
        current_observation_.segment(offset, action_dim) = joint_vel_rl; offset += action_dim;
        current_observation_.segment(offset, action_dim) = last_action_eigen; offset += action_dim;
        if (observation_mode_ == ObservationMode::kDepthDualInput) {
            current_observation_(offset++) = (*selected_depth_observation)(depth_tensor_dim);
            current_observation_(offset++) = (*selected_depth_observation)(depth_tensor_dim + 1);
            depth_input_ = selected_depth_observation->head(depth_tensor_dim);
        } else if (observation_mode_ == ObservationMode::kV11TwoRiser) {
            VecXf v11_feature = ro.v11_observation;
            // V11 training gates the two-riser actor channel unless commanded
            // forward velocity exceeds 0.05 m/s. Keep deployment ABI-equivalent.
            if (command(0) <= 0.05f) {
                v11_feature.setZero();
            }
            current_observation_.segment(offset, v11_feature_dim) = v11_feature;
            offset += v11_feature_dim;
        } else if (lidar_observation_dim_ > 0) {
            current_observation_.segment(offset, lidar_observation_dim_) = ro.lidar_observation;
            offset += lidar_observation_dim_;
        }
        if (offset != observation_dim_) {
            throw std::runtime_error("Internal M20 observation layout does not match the ONNX input");
        }

        if (!current_observation_.allFinite()) {
            if (!warned_invalid_observation_) {
                std::cerr << "Policy observation contains NaN/Inf; holding the default pose and stopping wheels."
                          << std::endl;
                warned_invalid_observation_ = true;
            }
            if (observation_mode_ == ObservationMode::kV11TwoRiser)
                return InterimV11DampingAction();
            robot_action.goal_joint_pos = dof_default_eigen_robot;
            robot_action.goal_joint_vel.setZero();
            return robot_action;
        }
        warned_invalid_observation_ = false;

        // The original finite rejection remains before clipping.
        for (int i=0; i<observation_dim_; ++i)
            current_observation_(i)=std::max(m20::trained::obs_low[i],
                std::min(m20::trained::obs_high[i],current_observation_(i)));
        alignment_observation_built_=current_observation_.size()==63;
        if (observation_mode_ == ObservationMode::kV11TwoRiser) {
            attempt_status_ = V11Status(ro, m20::alignment::mono());
            if (attempt_status_ != m20::v11::LeaseStatus::Ready) return InterimV11DampingAction();
        }
        attempt_status_ = m20::v11::LeaseStatus::Fault;
        alignment_infer_start_=m20::alignment::mono();
        current_action_eigen = Onnx_infer(current_observation_);
#ifdef M20_FSM_NO_MOTOR_TEST
        if (AfterInferenceForDiagnostics) AfterInferenceForDiagnostics(current_action_eigen);
#endif
        alignment_infer_end_=m20::alignment::mono();alignment_inferred_=true;
        std::copy_n(current_action_eigen.data(),16,alignment_raw_action_.begin());
        if (!current_action_eigen.allFinite()) {
            if (!warned_invalid_action_) {
                std::cerr << "Policy returned NaN/Inf; holding the default pose and stopping wheels."
                          << std::endl;
                warned_invalid_action_ = true;
            }
            if (observation_mode_ == ObservationMode::kV11TwoRiser)
                return InterimV11DampingAction();
            robot_action.goal_joint_pos = dof_default_eigen_robot;
            robot_action.goal_joint_vel.setZero();
            return robot_action;
        }
        warned_invalid_action_ = false;
        // Preserve raw target overflow rejection before action clipping.
        for (int i=0; i<action_dim; ++i)
            if (!std::isfinite(current_action_eigen(policy2robot_idx[i])*action_scale_robot[i]
                               +dof_default_eigen_robot(i))) return InterimV11DampingAction();
        current_action_eigen=current_action_eigen.cwiseMax(-m20::trained::action_clip)
                                .cwiseMin(m20::trained::action_clip);

        std::array<float,16> raw{},q_policy{},qd_policy{};
        for(int i=0;i<16;++i){
            raw[i]=current_action_eigen(i);
            const int idx=policy2robot_idx[i];
            q_policy[idx]=ro.joint_pos(i);qd_policy[idx]=ro.joint_vel(i);
        }
        const auto processed=m20::flat70395::Process(raw,q_policy,qd_policy,ro.v11_flat_terrain);
        for(int i=0;i<16;++i){
            current_action_eigen(i)=processed.history[i];
            tmp_action_eigen(i)=processed.target[policy2robot_idx[i]];
        }

        for (int i = 0; i < 4; ++i){
            robot_action.goal_joint_pos.segment(i*4, 3) = tmp_action_eigen.segment(i*4, 3);
            robot_action.goal_joint_vel(i*4+3) = tmp_action_eigen(i*4+3);
        }
        if (!robot_action.ConvertToMat().allFinite()) return InterimV11DampingAction();
        attempt_status_ = V11Status(ro, m20::alignment::mono());
        if (attempt_status_ != m20::v11::LeaseStatus::Ready) return InterimV11DampingAction();
        last_action_eigen = current_action_eigen;

        if (debug_policy_io_ && debug_policy_io_count_ < 20) {
            std::cout << "[M20_POLICY_DEBUG] step=" << debug_policy_io_count_
                      << " cmd=" << command.transpose()
                      << " gravity=" << projected_gravity.transpose()
                      << " joint_pos_rel=" << joint_pos_rl.transpose()
                      << " joint_vel_scaled=" << joint_vel_rl.transpose()
                      << " raw_action=" << current_action_eigen.transpose()
                      << " robot_cmd=" << tmp_action_eigen.transpose()
                      << std::endl;
            ++debug_policy_io_count_;
        }

        
        alignment_ready_=true;
        ++run_cnt_;
        ++time_step;
        return robot_action;
    }

    void setDefaultJointPos(const VecXf& pos){
        dof_pos_default_.setZero(motor_num); 
        for(int i=0;i<motor_num;++i) {
            dof_pos_default_(i) = pos(i);
        }
    }

    double getCurrentTime() {
        clock_gettime(1, &system_time);
        return system_time.tv_sec + system_time.tv_nsec / 1e9;
    }
};
