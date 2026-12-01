#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <limits>
#include <thread>

namespace {

class V11ObservationSourceTest final : public rclcpp::Node {
public:
    V11ObservationSourceTest() : Node("m20_v11_observation_source_test") {
        const char* contract = std::getenv("M20_V11_FEATURE_CONTRACT");
        const bool signed_edges = contract != nullptr &&
            (std::string(contract) == "v11_signed_edges_v2" ||
             std::string(contract) == "v11_signed_edges_rear_axle_v3");
        expected_layout_ = signed_edges
            ? "B1,signedH1,D1,B2,signedH2,D2"
            : "B1,H1,D1,B2,H2,D2";
        const auto qos = rclcpp::QoS(rclcpp::KeepLast(2))
                             .best_effort().durability_volatile();
        observation_subscription_ =
            create_subscription<std_msgs::msg::Float32MultiArray>(
                "/M20_V11_OBS", qos,
                [this](const std_msgs::msg::Float32MultiArray::SharedPtr message) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    ++observation_count_;
                    observation_valid_ = observation_valid_ && message->data.size() == 6;
                    observation_valid_ = observation_valid_ &&
                        message->layout.dim.size() == 1 &&
                        message->layout.dim[0].size == 6 &&
                        message->layout.dim[0].stride == 6 &&
                        message->layout.dim[0].label == expected_layout_;
                    if (message->data.size() != 6) {
                        return;
                    }
                    for (float value : message->data) {
                        observation_valid_ = observation_valid_ && std::isfinite(value);
                    }
                    observation_valid_ = observation_valid_ &&
                        message->data[0] <= 1.0F && message->data[3] <= 1.0F &&
                        std::abs(message->data[1]) <= 0.232F &&
                        std::abs(message->data[4]) <= 0.232F &&
                        message->data[2] <= 1.20F && message->data[5] <= 1.20F &&
                        (message->data[0] > 0.5F ||
                         (message->data[1] == 0.0F && message->data[2] == 0.0F)) &&
                        (message->data[3] > 0.5F ||
                         (message->data[4] == 0.0F && message->data[5] == 0.0F));
                });
        status_subscription_ =
            create_subscription<std_msgs::msg::Float32MultiArray>(
                "/M20_V11_STATUS", qos,
                [this](const std_msgs::msg::Float32MultiArray::SharedPtr message) {
                    std::lock_guard<std::mutex> lock(mutex_);
                    ++status_count_;
                    status_valid_ = status_valid_ && message->data.size() == 6;
                    if (message->data.size() != 6) {
                        return;
                    }
                    for (float value : message->data) {
                        status_valid_ = status_valid_ && std::isfinite(value);
                    }
                    if (message->data[0] > 0.5F) {
                        ++ready_status_count_;
                    }
                    last_cloud_age_ = message->data[1];
                    last_cloud_rate_ = message->data[2];
                    last_grid_coverage_ = message->data[3];
                    last_imu_age_ = message->data[4];
                    last_populated_cells_ = message->data[5];
                });
    }

    bool Passed() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return observation_count_ >= 100 && status_count_ >= 100 &&
            ready_status_count_ >= status_count_ * 9 / 10 &&
            observation_valid_ && status_valid_ && last_cloud_age_ <= 0.30F &&
            last_cloud_rate_ >= 5.0F && last_grid_coverage_ >= 0.05F &&
            last_imu_age_ <= 0.10F && last_populated_cells_ >= 18.0F;
    }

    void Print() const {
        std::lock_guard<std::mutex> lock(mutex_);
        std::cout << std::fixed << std::setprecision(3)
                  << "V11_OBS samples=" << observation_count_
                  << " valid=" << observation_valid_ << '\n'
                  << "V11_STATUS samples=" << status_count_
                  << " ready=" << ready_status_count_
                  << " cloud_age=" << last_cloud_age_
                  << " cloud_rate=" << last_cloud_rate_
                  << " grid_coverage=" << last_grid_coverage_
                  << " imu_age=" << last_imu_age_
                  << " cells=" << last_populated_cells_ << '\n'
                  << "V11 observation source preflight="
                  << (PassedUnlocked() ? "PASS" : "FAIL") << std::endl;
    }

private:
    bool PassedUnlocked() const {
        return observation_count_ >= 100 && status_count_ >= 100 &&
            ready_status_count_ >= status_count_ * 9 / 10 &&
            observation_valid_ && status_valid_ && last_cloud_age_ <= 0.30F &&
            last_cloud_rate_ >= 5.0F && last_grid_coverage_ >= 0.05F &&
            last_imu_age_ <= 0.10F && last_populated_cells_ >= 18.0F;
    }

    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr
        observation_subscription_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr
        status_subscription_;
    mutable std::mutex mutex_;
    uint64_t observation_count_ = 0;
    uint64_t status_count_ = 0;
    uint64_t ready_status_count_ = 0;
    bool observation_valid_ = true;
    bool status_valid_ = true;
    float last_cloud_age_ = std::numeric_limits<float>::infinity();
    float last_cloud_rate_ = 0.0F;
    float last_grid_coverage_ = 0.0F;
    float last_imu_age_ = std::numeric_limits<float>::infinity();
    float last_populated_cells_ = 0.0F;
    std::string expected_layout_;
};

}  // namespace

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<V11ObservationSourceTest>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() { executor.spin(); });
    std::this_thread::sleep_for(std::chrono::seconds(5));
    executor.cancel();
    spin_thread.join();
    node->Print();
    const bool passed = node->Passed();
    executor.remove_node(node);
    rclcpp::shutdown();
    return passed ? 0 : 1;
}
