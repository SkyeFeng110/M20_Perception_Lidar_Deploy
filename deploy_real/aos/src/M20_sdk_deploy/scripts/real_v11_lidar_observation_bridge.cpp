#include "v11_riser_extractor.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

constexpr float kCloudTimeoutSeconds = 0.30F;
constexpr float kImuTimeoutSeconds = 0.10F;
constexpr float kMinimumCloudRateHz = 5.0F;
constexpr float kMaximumPointRangeMetres = 3.0F;

struct Matrix3 {
    std::array<float, 9> value{};

    m20::v11::Point Multiply(const m20::v11::Point& point) const {
        return {
            value[0] * point.x + value[1] * point.y + value[2] * point.z,
            value[3] * point.x + value[4] * point.y + value[5] * point.z,
            value[6] * point.x + value[7] * point.y + value[8] * point.z,
        };
    }
};

bool QuaternionToGravityRotation(
    double qx, double qy, double qz, double qw, Matrix3& gravity_from_body) {
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!std::isfinite(norm) || norm < 1.0e-9) {
        return false;
    }
    qx /= norm;
    qy /= norm;
    qz /= norm;
    qw /= norm;
    const double r00 = 1.0 - 2.0 * (qy * qy + qz * qz);
    const double r01 = 2.0 * (qx * qy - qz * qw);
    const double r02 = 2.0 * (qx * qz + qy * qw);
    const double r10 = 2.0 * (qx * qy + qz * qw);
    const double r11 = 1.0 - 2.0 * (qx * qx + qz * qz);
    const double r12 = 2.0 * (qy * qz - qx * qw);
    const double r20 = 2.0 * (qx * qz - qy * qw);
    const double r21 = 2.0 * (qy * qz + qx * qw);
    const double r22 = 1.0 - 2.0 * (qx * qx + qy * qy);
    const double yaw = std::atan2(r10, r00);
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    gravity_from_body.value = {
        static_cast<float>(c * r00 + s * r10),
        static_cast<float>(c * r01 + s * r11),
        static_cast<float>(c * r02 + s * r12),
        static_cast<float>(-s * r00 + c * r10),
        static_cast<float>(-s * r01 + c * r11),
        static_cast<float>(-s * r02 + c * r12),
        static_cast<float>(r20), static_cast<float>(r21), static_cast<float>(r22),
    };
    return true;
}

float Seconds(const Clock::duration duration) {
    return std::chrono::duration<float>(duration).count();
}

template <typename T>
T ReadScalar(const std::uint8_t* data, bool big_endian) {
    std::array<std::uint8_t, sizeof(T)> bytes{};
    if (big_endian) {
        std::reverse_copy(data, data + sizeof(T), bytes.begin());
    } else {
        std::copy(data, data + sizeof(T), bytes.begin());
    }
    T value{};
    std::memcpy(&value, bytes.data(), sizeof(T));
    return value;
}

}  // namespace

class RealV11LidarObservationBridge final : public rclcpp::Node {
public:
    RealV11LidarObservationBridge()
        : Node("m20_real_v11_lidar_observation_bridge"),
          feature_mode_(m20::v11::FeatureModeFromEnvironment()),
          extractor_(feature_mode_) {
        const char* confirmed = std::getenv("M20_V11_LIDAR_FRAME_CONFIRMED");
        if (confirmed == nullptr || std::string(confirmed) != "I_CONFIRMED") {
            throw std::runtime_error(
                "lidar numeric frame is not acknowledged; set "
                "M20_V11_LIDAR_FRAME_CONFIRMED=I_CONFIRMED only after verifying that "
                "PointCloud2 xyz is expressed in the M20 base axes");
        }
        pointcloud_topic_ = declare_parameter<std::string>(
            "pointcloud_topic", "/LIDAR/POINTS_NX");
        imu_topic_ = declare_parameter<std::string>("imu_topic", "/IMU");
        points_are_gravity_aligned_ = declare_parameter<bool>(
            "points_are_gravity_aligned", false);

        const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(1))
                                   .reliable().durability_volatile();
        const auto imu_qos = rclcpp::SensorDataQoS().keep_last(2);
        const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(2))
                                    .best_effort().durability_volatile();
        observation_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/M20_V11_OBS", output_qos);
        status_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/M20_V11_STATUS", output_qos);
        cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            pointcloud_topic_, cloud_qos,
            [this](const sensor_msgs::msg::PointCloud2::SharedPtr message) {
                StoreCloud(*message);
            });
        imu_subscription_ = create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, imu_qos,
            [this](const sensor_msgs::msg::Imu::SharedPtr message) { StoreImu(*message); });
        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { Publish(); });
        RCLCPP_INFO(
            get_logger(),
            "V11 lidar bridge ready: %s + %s -> /M20_V11_OBS; gravity_aligned=%s",
            pointcloud_topic_.c_str(), imu_topic_.c_str(),
            points_are_gravity_aligned_ ? "true" : "false");
    }

private:
    struct CloudState {
        m20::v11::Feature detected{};
        Clock::time_point receive_time{};
        std::uint64_t generation = 0;
        std::size_t input_points = 0;
        std::size_t accepted_points = 0;
        std::size_t populated_cells = 0;
        float grid_coverage = 0.0F;
        float sample_rate_hz = 0.0F;
        bool geometry_ready = false;
        std::string frame_id;
        std::string error{"point cloud has not produced a frame"};
    };

    void StoreImu(const sensor_msgs::msg::Imu& message) {
        Matrix3 rotation;
        if (!QuaternionToGravityRotation(
                message.orientation.x, message.orientation.y, message.orientation.z,
                message.orientation.w, rotation)) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 1000, "rejecting invalid IMU quaternion");
            return;
        }
        std::lock_guard<std::mutex> lock(imu_mutex_);
        gravity_from_body_ = rotation;
        imu_receive_time_ = Clock::now();
        imu_valid_ = true;
    }

    bool GetFreshImu(Matrix3& rotation, float& age_seconds) const {
        if (points_are_gravity_aligned_) {
            rotation.value = {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F, 0.0F, 0.0F, 1.0F};
            age_seconds = 0.0F;
            return true;
        }
        std::lock_guard<std::mutex> lock(imu_mutex_);
        if (!imu_valid_) {
            age_seconds = std::numeric_limits<float>::infinity();
            return false;
        }
        age_seconds = Seconds(Clock::now() - imu_receive_time_);
        rotation = gravity_from_body_;
        return age_seconds <= kImuTimeoutSeconds;
    }

    bool FindXyzFields(
        const sensor_msgs::msg::PointCloud2& cloud,
        std::array<sensor_msgs::msg::PointField, 3>& fields) const {
        const std::array<std::string, 3> names{"x", "y", "z"};
        std::array<bool, 3> found{};
        for (const auto& field : cloud.fields) {
            for (std::size_t index = 0; index < names.size(); ++index) {
                if (field.name != names[index]) {
                    continue;
                }
                if (field.count != 1 ||
                    (field.datatype != sensor_msgs::msg::PointField::FLOAT32 &&
                     field.datatype != sensor_msgs::msg::PointField::FLOAT64)) {
                    return false;
                }
                const std::size_t width = field.datatype == sensor_msgs::msg::PointField::FLOAT32
                    ? sizeof(float) : sizeof(double);
                if (field.offset + width > cloud.point_step) {
                    return false;
                }
                fields[index] = field;
                found[index] = true;
            }
        }
        return found[0] && found[1] && found[2];
    }

    static float ReadCoordinate(
        const std::uint8_t* point, const sensor_msgs::msg::PointField& field,
        bool big_endian) {
        if (field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
            return ReadScalar<float>(point + field.offset, big_endian);
        }
        return static_cast<float>(ReadScalar<double>(point + field.offset, big_endian));
    }

    void StoreCloud(const sensor_msgs::msg::PointCloud2& cloud) {
        const auto now = Clock::now();
        Matrix3 gravity_from_body;
        float imu_age = 0.0F;
        if (!GetFreshImu(gravity_from_body, imu_age)) {
            SetCloudError("waiting for a fresh IMU quaternion");
            return;
        }
        std::array<sensor_msgs::msg::PointField, 3> fields{};
        const std::uint64_t expected_bytes = cloud.height == 0 ? 0 :
            static_cast<std::uint64_t>(cloud.height - 1) * cloud.row_step +
            static_cast<std::uint64_t>(cloud.width) * cloud.point_step;
        if (!FindXyzFields(cloud, fields) || cloud.height == 0 || cloud.width == 0 ||
            cloud.point_step == 0 || cloud.row_step < cloud.width * cloud.point_step ||
            expected_bytes > cloud.data.size()) {
            SetCloudError("malformed PointCloud2 xyz layout");
            return;
        }

        std::vector<m20::v11::Point> points;
        points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
        const float maximum_range_squared =
            kMaximumPointRangeMetres * kMaximumPointRangeMetres;
        for (std::uint32_t row = 0; row < cloud.height; ++row) {
            const std::size_t row_start = static_cast<std::size_t>(row) * cloud.row_step;
            for (std::uint32_t column = 0; column < cloud.width; ++column) {
                const std::size_t offset = row_start +
                    static_cast<std::size_t>(column) * cloud.point_step;
                const auto* raw = cloud.data.data() + offset;
                m20::v11::Point body{
                    ReadCoordinate(raw, fields[0], cloud.is_bigendian),
                    ReadCoordinate(raw, fields[1], cloud.is_bigendian),
                    ReadCoordinate(raw, fields[2], cloud.is_bigendian),
                };
                const float range_squared =
                    body.x * body.x + body.y * body.y + body.z * body.z;
                if (!std::isfinite(range_squared) || range_squared > maximum_range_squared) {
                    continue;
                }
                const auto gravity = gravity_from_body.Multiply(body);
                if (gravity.z >= -1.0F && gravity.z <= 1.5F) {
                    points.push_back(gravity);
                }
            }
        }
        const auto extraction = extractor_.Extract(points);

        std::lock_guard<std::mutex> lock(cloud_mutex_);
        if (cloud_state_.receive_time != Clock::time_point{}) {
            const float interval = Seconds(now - cloud_state_.receive_time);
            if (interval > 0.0F) {
                const float instantaneous_rate = 1.0F / interval;
                cloud_state_.sample_rate_hz = cloud_state_.sample_rate_hz == 0.0F
                    ? instantaneous_rate
                    : 0.9F * cloud_state_.sample_rate_hz + 0.1F * instantaneous_rate;
            }
        }
        cloud_state_.detected = extraction.feature;
        cloud_state_.receive_time = now;
        ++cloud_state_.generation;
        cloud_state_.input_points = static_cast<std::size_t>(cloud.width) * cloud.height;
        cloud_state_.accepted_points = extraction.accepted_points;
        cloud_state_.populated_cells = extraction.populated_cells;
        cloud_state_.grid_coverage = static_cast<float>(extraction.populated_cells) /
            static_cast<float>(m20::v11::RiserExtractor::kRows *
                               m20::v11::RiserExtractor::kColumns);
        cloud_state_.geometry_ready = extraction.geometry_ready;
        cloud_state_.frame_id = cloud.header.frame_id;
        cloud_state_.error = extraction.geometry_ready ? "" : "insufficient lidar grid geometry";
    }

    void SetCloudError(const std::string& error) {
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        cloud_state_.geometry_ready = false;
        cloud_state_.error = error;
    }

    CloudState GetCloudState() const {
        std::lock_guard<std::mutex> lock(cloud_mutex_);
        return cloud_state_;
    }

    void Publish() {
        const auto now = Clock::now();
        const CloudState cloud = GetCloudState();
        Matrix3 unused_rotation;
        float imu_age = std::numeric_limits<float>::infinity();
        const bool imu_fresh = GetFreshImu(unused_rotation, imu_age);
        const float cloud_age = cloud.receive_time == Clock::time_point{}
            ? std::numeric_limits<float>::infinity()
            : Seconds(now - cloud.receive_time);
        const bool ready = imu_fresh && cloud.geometry_ready &&
            cloud_age <= kCloudTimeoutSeconds && cloud.sample_rate_hz >= kMinimumCloudRateHz;

        std_msgs::msg::Float32MultiArray status;
        status.layout.dim.resize(1);
        status.layout.dim[0].label =
            "ready,cloud_age_s,cloud_rate_hz,grid_coverage,imu_age_s,populated_cells";
        status.layout.dim[0].size = 6;
        status.layout.dim[0].stride = 6;
        status.data = {
            ready ? 1.0F : 0.0F,
            std::isfinite(cloud_age) ? cloud_age : 999.0F,
            cloud.sample_rate_hz,
            cloud.grid_coverage,
            std::isfinite(imu_age) ? imu_age : 999.0F,
            static_cast<float>(cloud.populated_cells),
        };
        status_publisher_->publish(status);

        if (!ready) {
            tracker_.Reset();
            if (last_warning_ == Clock::time_point{} || Seconds(now - last_warning_) >= 2.0F) {
                last_warning_ = now;
                RCLCPP_WARN(
                    get_logger(),
                    "V11 observation held invalid: cloud_age=%.3f rate=%.1fHz coverage=%.3f "
                    "imu_age=%.3f cells=%zu frame=%s error=%s",
                    cloud_age, cloud.sample_rate_hz, cloud.grid_coverage, imu_age,
                    cloud.populated_cells, cloud.frame_id.c_str(), cloud.error.c_str());
            }
            return;
        }

        const bool new_sensor_frame = cloud.generation != processed_generation_;
        if (new_sensor_frame) {
            processed_generation_ = cloud.generation;
        }
        const auto feature = tracker_.Step(cloud.detected, new_sensor_frame);
        if (!m20::v11::IsValidFeature(feature, feature_mode_)) {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000, "internal V11 feature is invalid");
            return;
        }
        std_msgs::msg::Float32MultiArray observation;
        observation.layout.dim.resize(1);
        observation.layout.dim[0].label = m20::v11::FeatureLayoutLabel(feature_mode_);
        observation.layout.dim[0].size = 6;
        observation.layout.dim[0].stride = 6;
        observation.data.assign(feature.begin(), feature.end());
        observation_publisher_->publish(observation);

        if (last_stats_ == Clock::time_point{} || Seconds(now - last_stats_) >= 5.0F) {
            last_stats_ = now;
            RCLCPP_INFO(
                get_logger(),
                "V11 obs=[%.0f %.3f %.3f %.0f %.3f %.3f] cloud=%.1fHz "
                "input=%zu accepted=%zu cells=%zu frame=%s",
                feature[0], feature[1], feature[2], feature[3], feature[4], feature[5],
                cloud.sample_rate_hz, cloud.input_points, cloud.accepted_points,
                cloud.populated_cells, cloud.frame_id.c_str());
        }
    }

    std::string pointcloud_topic_;
    std::string imu_topic_;
    bool points_are_gravity_aligned_ = false;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr observation_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr status_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
    mutable std::mutex imu_mutex_;
    Matrix3 gravity_from_body_{};
    Clock::time_point imu_receive_time_{};
    bool imu_valid_ = false;
    mutable std::mutex cloud_mutex_;
    CloudState cloud_state_{};
    m20::v11::FeatureMode feature_mode_;
    m20::v11::RiserExtractor extractor_;
    m20::v11::FeatureTracker tracker_;
    std::uint64_t processed_generation_ = 0;
    Clock::time_point last_warning_{};
    Clock::time_point last_stats_{};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<RealV11LidarObservationBridge>());
    } catch (const std::exception& error) {
        std::cerr << "real_v11_lidar_observation_bridge failed: " << error.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
