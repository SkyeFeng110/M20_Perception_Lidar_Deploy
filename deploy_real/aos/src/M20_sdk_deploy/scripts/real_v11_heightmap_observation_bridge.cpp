#include "v11_riser_extractor.hpp"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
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
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

namespace {

using Clock = std::chrono::steady_clock;
using HeightGrid = m20::v11::RiserExtractor::HeightGrid;

constexpr float kMapTimeoutSeconds = 0.30F;
constexpr float kMinimumMapRateHz = 5.0F;
constexpr float kMinimumFiniteRatio = 0.40F;

float Seconds(const Clock::duration duration) {
    return std::chrono::duration<float>(duration).count();
}

float ReadFloat32(const std::uint8_t* data, bool big_endian) {
    std::array<std::uint8_t, sizeof(float)> bytes{};
    if (big_endian) {
        std::reverse_copy(data, data + sizeof(float), bytes.begin());
    } else {
        std::copy(data, data + sizeof(float), bytes.begin());
    }
    float value = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(&value, bytes.data(), sizeof(float));
    return value;
}

}  // namespace

class RealV11HeightmapObservationBridge final : public rclcpp::Node {
public:
    RealV11HeightmapObservationBridge()
        : Node("m20_real_v11_heightmap_observation_bridge"),
          feature_mode_(m20::v11::FeatureModeFromEnvironment()),
          extractor_(feature_mode_) {
        const char* confirmed = std::getenv("M20_V11_HEIGHTMAP_CONTRACT_CONFIRMED");
        if (confirmed == nullptr || std::string(confirmed) != "I_CONFIRMED") {
            throw std::runtime_error(
                "PGTT heightmap contract is not acknowledged; verify a 21x15 yaw-local "
                "grid with x=1.25..-0.75 and y=0.70..-0.70, then set "
                "M20_V11_HEIGHTMAP_CONTRACT_CONFIRMED=I_CONFIRMED");
        }

        heightmap_topic_ = declare_parameter<std::string>(
            "heightmap_topic", "/m20/policy/terrain_21x15");
        message_type_ = declare_parameter<std::string>("message_type", "image");
        x_descending_ = declare_parameter<bool>("x_descending", true);
        y_descending_ = declare_parameter<bool>("y_descending", true);

        const auto input_qos = rclcpp::QoS(rclcpp::KeepLast(1))
                                   .reliable().durability_volatile();
        const auto output_qos = rclcpp::QoS(rclcpp::KeepLast(2))
                                    .best_effort().durability_volatile();
        observation_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/M20_V11_OBS", output_qos);
        status_publisher_ = create_publisher<std_msgs::msg::Float32MultiArray>(
            "/M20_V11_STATUS", output_qos);

        if (message_type_ == "image") {
            image_subscription_ = create_subscription<sensor_msgs::msg::Image>(
                heightmap_topic_, input_qos,
                [this](const sensor_msgs::msg::Image::SharedPtr message) {
                    StoreImage(*message);
                });
        } else if (message_type_ == "float32_multi_array") {
            array_subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
                heightmap_topic_, input_qos,
                [this](const std_msgs::msg::Float32MultiArray::SharedPtr message) {
                    StoreArray(*message);
                });
        } else if (message_type_ == "pointcloud2") {
            cloud_subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
                heightmap_topic_, input_qos,
                [this](const sensor_msgs::msg::PointCloud2::SharedPtr message) {
                    StorePointCloud(*message);
                });
        } else {
            throw std::runtime_error(
                "message_type must be image, float32_multi_array, or pointcloud2");
        }

        timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { Publish(); });
        RCLCPP_INFO(
            get_logger(),
            "V11 PGTT bridge ready: %s (%s), 21x15 x_descending=%s "
            "y_descending=%s -> /M20_V11_OBS",
            heightmap_topic_.c_str(), message_type_.c_str(),
            x_descending_ ? "true" : "false", y_descending_ ? "true" : "false");
    }

private:
    struct MapState {
        m20::v11::Feature detected{};
        Clock::time_point receive_time{};
        std::uint64_t generation = 0;
        std::size_t finite_cells = 0;
        float finite_ratio = 0.0F;
        float sample_rate_hz = 0.0F;
        bool geometry_ready = false;
        std::string frame_id;
        std::string error{"heightmap has not produced a frame"};
    };

    void StoreImage(const sensor_msgs::msg::Image& message) {
        constexpr std::uint32_t rows = m20::v11::RiserExtractor::kRows;
        constexpr std::uint32_t columns = m20::v11::RiserExtractor::kColumns;
        constexpr std::uint32_t row_bytes = columns * sizeof(float);
        if (message.height != rows || message.width != columns ||
            message.encoding != "32FC1" || message.step < row_bytes ||
            message.data.size() < static_cast<std::size_t>(message.step) * rows) {
            SetMapError("expected sensor_msgs/Image 21x15 32FC1 with valid step/data");
            return;
        }

        HeightGrid grid{};
        for (std::uint32_t row = 0; row < rows; ++row) {
            const auto* source = message.data.data() +
                static_cast<std::size_t>(row) * message.step;
            for (std::uint32_t column = 0; column < columns; ++column) {
                grid[static_cast<std::size_t>(row * columns + column)] =
                    ReadFloat32(source + column * sizeof(float), message.is_bigendian != 0);
            }
        }
        StoreGrid(grid, message.header.frame_id);
    }

    void StoreArray(const std_msgs::msg::Float32MultiArray& message) {
        constexpr std::size_t cells =
            m20::v11::RiserExtractor::kRows * m20::v11::RiserExtractor::kColumns;
        if (message.layout.data_offset != 0 || message.data.size() != cells) {
            SetMapError("expected Float32MultiArray with data_offset=0 and 315 cells");
            return;
        }
        const auto& dimensions = message.layout.dim;
        const bool layout_valid = dimensions.empty() ||
            (dimensions.size() == 1 && dimensions[0].size == cells) ||
            (dimensions.size() == 2 &&
             dimensions[0].size == m20::v11::RiserExtractor::kRows &&
             dimensions[1].size == m20::v11::RiserExtractor::kColumns);
        if (!layout_valid) {
            SetMapError("Float32MultiArray layout is not empty, [315], or [21,15]");
            return;
        }
        HeightGrid grid{};
        std::copy(message.data.begin(), message.data.end(), grid.begin());
        StoreGrid(grid, "float32_multi_array");
    }

    void StorePointCloud(const sensor_msgs::msg::PointCloud2& message) {
        constexpr std::uint32_t rows = m20::v11::RiserExtractor::kRows;
        constexpr std::uint32_t columns = m20::v11::RiserExtractor::kColumns;
        if (message.height != rows || message.width != columns ||
            message.point_step < 3U * sizeof(float) ||
            message.row_step < message.point_step * columns ||
            message.data.size() < static_cast<std::size_t>(message.row_step) * rows ||
            message.header.frame_id != "base_link_dog") {
            SetMapError(
                "expected organized PointCloud2 21x15 in base_link_dog with valid steps/data");
            return;
        }

        std::array<std::uint32_t, 3> offsets{};
        const std::array<std::string, 3> names{"x", "y", "z"};
        for (std::size_t axis = 0; axis < names.size(); ++axis) {
            const auto field = std::find_if(
                message.fields.begin(), message.fields.end(),
                [&names, axis](const sensor_msgs::msg::PointField& candidate) {
                    return candidate.name == names[axis];
                });
            if (field == message.fields.end() ||
                field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
                field->count != 1 || field->offset + sizeof(float) > message.point_step) {
                SetMapError("PointCloud2 must contain scalar FLOAT32 x/y/z fields");
                return;
            }
            offsets[axis] = field->offset;
        }

        HeightGrid grid{};
        for (std::uint32_t row = 0; row < rows; ++row) {
            const float expected_x = 1.25F - 0.10F * static_cast<float>(row);
            for (std::uint32_t column = 0; column < columns; ++column) {
                const float expected_y = 0.70F - 0.10F * static_cast<float>(column);
                const auto* point = message.data.data() +
                    static_cast<std::size_t>(row) * message.row_step +
                    static_cast<std::size_t>(column) * message.point_step;
                const float x = ReadFloat32(
                    point + offsets[0], message.is_bigendian != 0);
                const float y = ReadFloat32(
                    point + offsets[1], message.is_bigendian != 0);
                if (!std::isfinite(x) || !std::isfinite(y) ||
                    std::abs(x - expected_x) > 1.0e-4F ||
                    std::abs(y - expected_y) > 1.0e-4F) {
                    SetMapError("PointCloud2 x/y coordinates do not match the PGTT 21x15 ABI");
                    return;
                }
                grid[static_cast<std::size_t>(row * columns + column)] =
                    ReadFloat32(point + offsets[2], message.is_bigendian != 0);
            }
        }
        StoreGrid(grid, message.header.frame_id);
    }

    void StoreGrid(const HeightGrid& grid, const std::string& frame_id) {
        const auto now = Clock::now();
        const auto extraction = extractor_.ExtractHeightGrid(
            grid, x_descending_, y_descending_);
        const float finite_ratio = static_cast<float>(extraction.populated_cells) /
            static_cast<float>(grid.size());
        const bool geometry_ready = extraction.geometry_ready &&
            finite_ratio >= kMinimumFiniteRatio;

        std::lock_guard<std::mutex> lock(map_mutex_);
        if (map_state_.receive_time != Clock::time_point{}) {
            const float interval = Seconds(now - map_state_.receive_time);
            if (interval > 0.0F) {
                const float instantaneous_rate = 1.0F / interval;
                map_state_.sample_rate_hz = map_state_.sample_rate_hz == 0.0F
                    ? instantaneous_rate
                    : 0.9F * map_state_.sample_rate_hz + 0.1F * instantaneous_rate;
            }
        }
        map_state_.detected = extraction.feature;
        map_state_.receive_time = now;
        ++map_state_.generation;
        map_state_.finite_cells = extraction.populated_cells;
        map_state_.finite_ratio = finite_ratio;
        map_state_.geometry_ready = geometry_ready;
        map_state_.frame_id = frame_id;
        map_state_.error = geometry_ready ? "" : "PGTT finite-cell ratio is below 0.40";
    }

    void SetMapError(const std::string& error) {
        std::lock_guard<std::mutex> lock(map_mutex_);
        map_state_.geometry_ready = false;
        map_state_.error = error;
    }

    MapState GetMapState() const {
        std::lock_guard<std::mutex> lock(map_mutex_);
        return map_state_;
    }

    void Publish() {
        const auto now = Clock::now();
        const MapState map = GetMapState();
        const float map_age = map.receive_time == Clock::time_point{}
            ? std::numeric_limits<float>::infinity()
            : Seconds(now - map.receive_time);
        const bool ready = map.geometry_ready && map_age <= kMapTimeoutSeconds &&
            map.sample_rate_hz >= kMinimumMapRateHz;

        std_msgs::msg::Float32MultiArray status;
        status.layout.dim.resize(1);
        status.layout.dim[0].label =
            "ready,map_age_s,map_rate_hz,finite_ratio,aux_age_s,finite_cells";
        status.layout.dim[0].size = 6;
        status.layout.dim[0].stride = 6;
        status.data = {
            ready ? 1.0F : 0.0F,
            std::isfinite(map_age) ? map_age : 999.0F,
            map.sample_rate_hz,
            map.finite_ratio,
            0.0F,
            static_cast<float>(map.finite_cells),
        };
        status_publisher_->publish(status);

        if (!ready) {
            tracker_.Reset();
            if (last_warning_ == Clock::time_point{} || Seconds(now - last_warning_) >= 2.0F) {
                last_warning_ = now;
                RCLCPP_WARN(
                    get_logger(),
                    "V11 PGTT observation held invalid: age=%.3f rate=%.1fHz "
                    "finite=%.3f cells=%zu frame=%s error=%s",
                    map_age, map.sample_rate_hz, map.finite_ratio, map.finite_cells,
                    map.frame_id.c_str(), map.error.c_str());
            }
            return;
        }

        const bool new_sensor_frame = map.generation != processed_generation_;
        if (new_sensor_frame) {
            processed_generation_ = map.generation;
        }
        const auto feature = tracker_.Step(map.detected, new_sensor_frame);
        if (!m20::v11::IsValidFeature(feature, feature_mode_)) {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000, "internal V11 PGTT feature is invalid");
            return;
        }

        std_msgs::msg::Float32MultiArray observation;
        observation.layout.dim.resize(1);
        observation.layout.dim[0].label = m20::v11::FeatureLayoutLabel(feature_mode_);
        observation.layout.dim[0].size = 6;
        observation.layout.dim[0].stride = 6;
        observation.data.assign(feature.begin(), feature.end());
        observation_publisher_->publish(observation);
    }

    std::string heightmap_topic_;
    std::string message_type_;
    bool x_descending_ = true;
    bool y_descending_ = true;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr observation_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr status_publisher_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_subscription_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
    rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr array_subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
    mutable std::mutex map_mutex_;
    MapState map_state_{};
    m20::v11::FeatureMode feature_mode_;
    m20::v11::RiserExtractor extractor_;
    m20::v11::FeatureTracker tracker_;
    std::uint64_t processed_generation_ = 0;
    Clock::time_point last_warning_{};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<RealV11HeightmapObservationBridge>());
    } catch (const std::exception& error) {
        std::cerr << "real_v11_heightmap_observation_bridge failed: "
                  << error.what() << std::endl;
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}
