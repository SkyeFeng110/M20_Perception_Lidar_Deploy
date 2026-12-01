#include <rclcpp/rclcpp.hpp>

#include <drdds/msg/joints_data.hpp>
#include <drdds/msg/imu_data.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace {

using Clock = std::chrono::steady_clock;

double Seconds(const Clock::duration duration) {
    return std::chrono::duration<double>(duration).count();
}

class RobotStateSourceTest final : public rclcpp::Node {
public:
    RobotStateSourceTest() : Node("m20_robot_state_source_test") {
        auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1))
                             .best_effort().durability_volatile();
        joint_callback_group_ = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        imu_callback_group_ = create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions joint_options;
        joint_options.callback_group = joint_callback_group_;
        rclcpp::SubscriptionOptions imu_options;
        imu_options.callback_group = imu_callback_group_;
        joints_sub_ = create_subscription<drdds::msg::JointsData>(
            "/JOINTS_DATA", state_qos,
            [this](const drdds::msg::JointsData::SharedPtr message) {
                std::lock_guard<std::mutex> lock(statistics_mutex_);
                const auto now = Clock::now();
                if (joint_count_ > 0) {
                    joint_max_gap_seconds_ = std::max(
                        joint_max_gap_seconds_, Seconds(now - joint_last_receive_));
                } else {
                    joint_first_receive_ = now;
                }
                joint_last_receive_ = now;
                ++joint_count_;

                const double stamp = rclcpp::Time(message->header.stamp).seconds();
                if (joint_count_ == 1 || stamp != joint_last_stamp_) {
                    ++joint_stamp_changes_;
                }
                joint_last_stamp_ = stamp;
                joint_values_finite_ = joint_values_finite_ && std::isfinite(stamp);
                for (size_t index = 0; index < 16; ++index) {
                    const auto& joint = message->data.joints_data[index];
                    joint_values_finite_ = joint_values_finite_ &&
                        std::isfinite(joint.position) &&
                        std::isfinite(joint.velocity) &&
                        std::isfinite(joint.torque);
                    if (joint.status_word != 1) {
                        joint_status_ok_ = false;
                        bad_joint_index_ = static_cast<int>(index);
                        bad_joint_status_ = joint.status_word;
                    }
                }
            }, joint_options);
        imu_sub_ = create_subscription<drdds::msg::ImuData>(
            "/M20_IMU_BRIDGE", state_qos,
            [this](const drdds::msg::ImuData::SharedPtr message) {
                std::lock_guard<std::mutex> lock(statistics_mutex_);
                const auto now = Clock::now();
                if (imu_count_ > 0) {
                    imu_max_gap_seconds_ = std::max(
                        imu_max_gap_seconds_, Seconds(now - imu_last_receive_));
                } else {
                    imu_first_receive_ = now;
                }
                imu_last_receive_ = now;
                ++imu_count_;

                const double stamp = rclcpp::Time(message->header.stamp).seconds();
                if (imu_count_ == 1 || stamp != imu_last_stamp_) {
                    ++imu_stamp_changes_;
                }
                imu_last_stamp_ = stamp;
                imu_values_finite_ = imu_values_finite_ &&
                    std::isfinite(stamp) &&
                    std::isfinite(message->data.roll) &&
                    std::isfinite(message->data.pitch) &&
                    std::isfinite(message->data.yaw) &&
                    std::isfinite(message->data.omega_x) &&
                    std::isfinite(message->data.omega_y) &&
                    std::isfinite(message->data.omega_z) &&
                    std::isfinite(message->data.acc_x) &&
                    std::isfinite(message->data.acc_y) &&
                    std::isfinite(message->data.acc_z);
            }, imu_options);
    }

    bool Passed() const {
        std::lock_guard<std::mutex> lock(statistics_mutex_);
        return PassedUnlocked();
    }

    void ResetStatistics() {
        std::lock_guard<std::mutex> lock(statistics_mutex_);
        joint_count_ = 0;
        imu_count_ = 0;
        joint_stamp_changes_ = 0;
        imu_stamp_changes_ = 0;
        joint_last_stamp_ = std::numeric_limits<double>::quiet_NaN();
        imu_last_stamp_ = std::numeric_limits<double>::quiet_NaN();
        joint_max_gap_seconds_ = 0.0;
        imu_max_gap_seconds_ = 0.0;
        joint_first_receive_ = {};
        joint_last_receive_ = {};
        imu_first_receive_ = {};
        imu_last_receive_ = {};
        joint_values_finite_ = true;
        imu_values_finite_ = true;
        joint_status_ok_ = true;
        bad_joint_index_ = -1;
        bad_joint_status_ = 0;
        evaluation_time_ = {};
    }

    void PrintReport() const {
        std::lock_guard<std::mutex> lock(statistics_mutex_);
        PrintReportUnlocked();
    }

    void SetEvaluationTime(const Clock::time_point time) {
        std::lock_guard<std::mutex> lock(statistics_mutex_);
        evaluation_time_ = time;
    }

private:
    bool PassedUnlocked() const {
        const auto now = evaluation_time_ == Clock::time_point{} ?
            Clock::now() : evaluation_time_;
        const bool enough_joint_samples = joint_count_ >= 200;
        const bool enough_imu_samples = imu_count_ >= 40;
        const bool joint_stamps_fresh = joint_stamp_changes_ >= joint_count_ * 9 / 10;
        const bool imu_stamps_fresh = imu_stamp_changes_ >= imu_count_ * 9 / 10;
        const bool joint_receive_fresh = joint_count_ > 0 &&
            Seconds(now - joint_last_receive_) < 0.10;
        const bool imu_receive_fresh = imu_count_ > 0 &&
            Seconds(now - imu_last_receive_) < 0.10;
        return enough_joint_samples && enough_imu_samples &&
            joint_stamps_fresh && imu_stamps_fresh &&
            joint_receive_fresh && imu_receive_fresh &&
            joint_max_gap_seconds_ < 0.10 && imu_max_gap_seconds_ < 0.10 &&
            joint_values_finite_ && imu_values_finite_ && joint_status_ok_;
    }

    void PrintReportUnlocked() const {
        const auto now = evaluation_time_ == Clock::time_point{} ?
            Clock::now() : evaluation_time_;
        const double joint_duration = joint_count_ > 1 ?
            Seconds(joint_last_receive_ - joint_first_receive_) : 0.0;
        const double imu_duration = imu_count_ > 1 ?
            Seconds(imu_last_receive_ - imu_first_receive_) : 0.0;
        const double joint_rate = joint_duration > 0.0 ?
            static_cast<double>(joint_count_ - 1) / joint_duration : 0.0;
        const double imu_rate = imu_duration > 0.0 ?
            static_cast<double>(imu_count_ - 1) / imu_duration : 0.0;
        std::cout << std::fixed << std::setprecision(3)
                  << "JOINTS_DATA samples=" << joint_count_
                  << " rate=" << joint_rate << " Hz"
                  << " max_gap=" << joint_max_gap_seconds_ << " s"
                  << " stamp_changes=" << joint_stamp_changes_ << '\n'
                  << "M20_IMU_BRIDGE samples=" << imu_count_
                  << " rate=" << imu_rate << " Hz"
                  << " max_gap=" << imu_max_gap_seconds_ << " s"
                  << " stamp_changes=" << imu_stamp_changes_ << '\n';
        std::cout << "Checks: joint_samples=" << (joint_count_ >= 200)
                  << " imu_samples=" << (imu_count_ >= 40)
                  << " joint_stamps="
                  << (joint_stamp_changes_ >= joint_count_ * 9 / 10)
                  << " imu_stamps="
                  << (imu_stamp_changes_ >= imu_count_ * 9 / 10)
                  << " joint_fresh="
                  << (joint_count_ > 0 &&
                      Seconds(now - joint_last_receive_) < 0.10)
                  << " imu_fresh="
                  << (imu_count_ > 0 &&
                      Seconds(now - imu_last_receive_) < 0.10)
                  << " joint_finite=" << joint_values_finite_
                  << " imu_finite=" << imu_values_finite_
                  << " motor_status=" << joint_status_ok_ << '\n';
        if (!joint_status_ok_) {
            std::cout << "Motor status failure: joint=" << bad_joint_index_
                      << " status_word=0x" << std::hex << bad_joint_status_
                      << std::dec << '\n';
        }
        std::cout << "Robot state source preflight="
                  << (PassedUnlocked() ? "PASS" : "FAIL") << std::endl;
    }

    rclcpp::Subscription<drdds::msg::JointsData>::SharedPtr joints_sub_;
    rclcpp::Subscription<drdds::msg::ImuData>::SharedPtr imu_sub_;
    rclcpp::CallbackGroup::SharedPtr joint_callback_group_;
    rclcpp::CallbackGroup::SharedPtr imu_callback_group_;
    uint64_t joint_count_ = 0;
    uint64_t imu_count_ = 0;
    uint64_t joint_stamp_changes_ = 0;
    uint64_t imu_stamp_changes_ = 0;
    double joint_last_stamp_ = std::numeric_limits<double>::quiet_NaN();
    double imu_last_stamp_ = std::numeric_limits<double>::quiet_NaN();
    double joint_max_gap_seconds_ = 0.0;
    double imu_max_gap_seconds_ = 0.0;
    Clock::time_point joint_first_receive_{};
    Clock::time_point joint_last_receive_{};
    Clock::time_point imu_first_receive_{};
    Clock::time_point imu_last_receive_{};
    bool joint_values_finite_ = true;
    bool imu_values_finite_ = true;
    bool joint_status_ok_ = true;
    int bad_joint_index_ = -1;
    uint16_t bad_joint_status_ = 0;
    Clock::time_point evaluation_time_{};
    mutable std::mutex statistics_mutex_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotStateSourceTest>();
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });
    // Bare-DDS discovery may perturb the source when this participant first
    // joins.  It may settle, but it must then produce a clean five-second
    // window.  Reuse this participant between attempts so preflight does not
    // repeatedly trigger discovery itself.
    bool passed = false;
    for (int attempt = 1; attempt <= 6 && !passed; ++attempt) {
        node->ResetStatistics();
        std::this_thread::sleep_for(std::chrono::seconds(5));
        node->SetEvaluationTime(Clock::now());
        passed = node->Passed();
        if (!passed) {
            std::cout << "Robot state settling; retrying steady window "
                      << attempt << "/6" << std::endl;
        }
    }
    executor.cancel();
    spin_thread.join();
    executor.remove_node(node);
    node->PrintReport();
    rclcpp::shutdown();
    return passed ? 0 : 1;
}
