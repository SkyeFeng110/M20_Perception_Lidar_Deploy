#include <fstream>
#include <csignal>
#include <thread>
#include <unistd.h>

#include <rclcpp/rclcpp.hpp>
#include <staircase_msgs/msg/registered_scan.hpp>

#include "current_cloud.hpp"
#include "model_height_grid.hpp"
#include "m20_flat_reach_scan.hpp"
#include "source_identity.hpp"
#include "height_grid_memory.hpp"
#include "timing_trace.hpp"

using namespace gos6d;
using Clock = std::chrono::steady_clock;
namespace height = gos6d::height;

static Json load_json(const std::string& path) {
    std::ifstream input(path);
    if (!input) {
        throw std::runtime_error("cannot read " + path);
    }
    Json value;
    input >> value;
    return value;
}
static Vec vector(const Json& values) {
    if (!values.is_array() || values.size() != 3) {
        throw std::invalid_argument("position layout");
    }
    return {
        values[0].get<double>(),
        values[1].get<double>(),
        values[2].get<double>(),
    };
}
static Eigen::Matrix3d quaternion_rotation(
    const std::array<double, 4>& q) {
    const double x = q[0], y = q[1], z = q[2], w = q[3];
    double norm = 0;
    for (double value : q) {
        norm += value * value;
    }
    if (!std::isfinite(norm) || std::abs(norm - 1) > .04) {
        throw std::invalid_argument("orientation");
    }
    Eigen::Matrix3d rotation;
    rotation <<
        1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
        2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
        2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y);
    return rotation;
}

static double wall() {
    return std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
}
static double elapsed(Clock::time_point begin) {
    return std::chrono::duration<double, std::milli>(
        Clock::now() - begin).count();
}
static double stamp(const builtin_interfaces::msg::Time& value) {
    return value.sec + value.nanosec * 1e-9;
}

enum class ExpiryPhase { BeforeCompute, AfterCompute };
enum class SourceFreshness { Fresh, Expired, Future, Invalid };
static SourceFreshness source_freshness(double age, double timeout) {
    if (!(std::isfinite(age) && std::isfinite(timeout) && timeout > 0)) {
        return SourceFreshness::Invalid;
    }
    if (age < -.05) {
        return SourceFreshness::Future;
    }
    return age < timeout ? SourceFreshness::Fresh : SourceFreshness::Expired;
}
struct SourceExpired : std::runtime_error {
    explicit SourceExpired(ExpiryPhase phase)
        : std::runtime_error(
              phase == ExpiryPhase::BeforeCompute
                  ? "source_expired_before_compute"
                  : "source_expired_after_compute") {}
};
struct RoiFrameSkipped {};
static void require_fresh_source(double age, double timeout, ExpiryPhase phase) {
    const auto freshness = source_freshness(age, timeout);
    if (freshness == SourceFreshness::Expired) {
        throw SourceExpired(phase);
    }
    if (freshness != SourceFreshness::Fresh) {
        throw std::runtime_error("invalid_source_clock");
    }
}

int main(int argc, char** argv) {
    try {
        if (argc != 8) {
            std::cerr
                << "reader_height_grid PARAMS GEOMETRY ACTOR PROFILE DDS SECONDS OUTPUT\n";
            return 2;
        }
        const Json parameters = load_json(argv[1]);
        const Json geometry_profile = load_json(argv[2]);
        const Json actor_limits = load_json(argv[3]);
        (void)parameters;
        (void)actor_limits;
        const Json profile = load_json(argv[4]);
        const double seconds = std::stod(argv[6]);
        const double timeout = profile.at("source_timeout_s");
        const bool diagnostics = gos6d::extra_diagnostics_enabled();
        if (!(seconds >= 0 && seconds <= 120 && timeout > 0 && timeout <= .5) ||
            std::ifstream(argv[7]).good()) {
            throw std::invalid_argument(
                "new run required; seconds=0 means continuous");
        }
        if (profile.at("frame") != "gos_odom" ||
            profile.at("contract") != "v11_signed_edges_v2") {
            throw std::invalid_argument("profile contract/frame");
        }
        const Vec offset = vector(profile.at("base_in_lio_xyz_m"));
        GeometryConfig configuration(geometry_profile);
        std::ostream wire(std::cout.rdbuf());
        std::cout.rdbuf(std::cerr.rdbuf());
        height::ModelHeightGrid grid(height::FeatureMode::SignedEdges,
            height::ModelHeightGrid::kMaximumHistorySeconds,
            height::HistoryMode::LatestObservedFineCell, timeout);
        SourceIdentityGuard source_identity;
        setenv("ROS_DOMAIN_ID", "87", 1);
        setenv("ROS_LOCALHOST_ONLY", "0", 1);
        setenv("FASTRTPS_DEFAULT_PROFILES_FILE", argv[5], 1);
        int rosargc = 1;
        rclcpp::init(rosargc, argv);
        auto node = std::make_shared<rclcpp::Node>(
            "gos_model_height_grid_reader");
        const std::string epoch =
            std::to_string(Clock::now().time_since_epoch().count());
        uint64_t seq = 0;
        Json rows = Json::array(), maxima = Json::object();
        uint64_t received = 0, published = 0, nonzero = 0, expired = 0,
                 healthy = 0, zero = 0, roi_skipped = 0;
        double previous_stamp = 0;
        auto previous_receipt = Clock::now();
        uint64_t event_count = 0;
        gos6d::TimingTrace trace(
            std::string(argv[7]) + ".timing.bin",
            diagnostics && profile.value("timing_trace", false));
        std::ofstream events;
        if (diagnostics) {
            events.open(std::string(argv[7]) + ".events.jsonl");
        }
        const std::string topic =
            "/staircase_gos_direct/registered_scan";
        auto subscription =
            node->create_subscription<staircase_msgs::msg::RegisteredScan>(
                topic, rclcpp::QoS(1).reliable(),
                [&](staircase_msgs::msg::RegisteredScan::SharedPtr msg,
                    const rclcpp::MessageInfo& message_info) {
                    ++received;
                    ++seq;
                    const double acquisition = stamp(msg->cloud.header.stamp);
                    const auto begin = Clock::now();
                    Json timing = {
                        {"source_seq", seq},
                        {"source_stamp_s", acquisition},
                        {"entry_age_ms", (wall() - acquisition) * 1000},
                    };
                    timing["receipt_gap_ms"] = received > 1
                        ? std::chrono::duration<double, std::milli>(
                              begin - previous_receipt).count()
                        : 0.;
                    previous_receipt = begin;
                    Json packet = {
                        {"schema", 1},
                        {"source", "gos_staircase"},
                        {"contract", "v11_signed_edges_v2"},
                        {"layout", "B1,signedH1,D1,B2,signedH2,D2"},
                        {"frame", "gos_odom"},
                        {"epoch", epoch},
                        {"diag_session",
                         std::string(32 - std::min<size_t>(32, epoch.size()), '0') +
                             epoch},
                        {"source_seq", seq},
                        {"publish_seq", seq},
                        {"source_stamp_s", acquisition},
                        {"features", Features{}},
                        {"detected_features", Features{}},
                        {"source_valid", false},
                        {"processing_ok", false},
                        {"observation_status", "invalid"},
                        {"valid", false},
                        {"policy_input", false},
                        {"fixture", false},
                        {"extrinsic_verified", false},
                        {"height_verified", false},
                        {"flat_verified", false},
                        {"tracker_applied", false},
                        {"reason", "no_current_edge"},
                        {"perception_status", "invalid_source"},
                        {"support_phase", "surface_unobserved"},
                        {"point_memory", {
                            {"enabled", true},
                            {"mode", "model_height_grid_world_history"},
                            {"history_seconds", height::ModelHeightGrid::kMaximumHistorySeconds},
                            {"used_history", false},
                        }},
                    };
                    bool skip_packet = false;
                    try {
                        const auto& callback_gid =
                            message_info.get_rmw_message_info().publisher_gid;
                        const auto identity = source_identity.observe(
                            callback_gid.data, sizeof(callback_gid.data));
                        if (identity == SourceIdentityObservation::Changed ||
                            identity == SourceIdentityObservation::Rejected) {
                            throw std::runtime_error(source_identity.reason());
                        }
                        const auto publishers =
                            node->get_publishers_info_by_topic(topic);
                        if (publishers.size() != 1 ||
                            publishers[0].node_name() !=
                                "staircase_gos_perception_inputs") {
                            throw std::runtime_error("registered_publisher");
                        }
                        const auto& graph_gid = publishers[0].endpoint_gid();
                        if (!source_identity.matches(
                                graph_gid.data(), graph_gid.size())) {
                            source_identity.block("registered_publisher_gid");
                            throw std::runtime_error(source_identity.reason());
                        }
                        if (msg->cloud.header.frame_id != "gos_odom" ||
                            msg->odometry.header.frame_id !=
                                msg->cloud.header.frame_id ||
                            std::abs(
                                stamp(msg->odometry.header.stamp) -
                                acquisition) > .02) {
                            throw std::runtime_error("atomic_frame_stamp");
                        }
                        if (acquisition <= previous_stamp) {
                            throw std::runtime_error("reordered_source");
                        }
                        require_fresh_source(
                            wall() - acquisition, timeout,
                            ExpiryPhase::BeforeCompute);
                        previous_stamp = acquisition;
                        const auto decode_begin = Clock::now();
                        const auto& p = msg->odometry.pose.pose.position;
                        const auto& q = msg->odometry.pose.pose.orientation;
                        const Vec position(p.x, p.y, p.z);
                        const std::array<double, 4> quaternion{
                            q.x, q.y, q.z, q.w};
                        const auto rotation_matrix =
                            quaternion_rotation(quaternion);
                        if (!position.allFinite()) {
                            throw std::invalid_argument("invalid position");
                        }
                        auto cloud = decode_current_cloud(
                            msg->cloud,
                            configuration.current_support_geometry);
                        std::vector<height::WorldPoint> world;
                        world.reserve(cloud.all.size());
                        for (const auto& point : cloud.all) {
                            world.push_back(
                                {point.x(), point.y(), point.z()});
                        }
                        timing["input_points"] = world.size();
                        timing["support_points"] = cloud.support.size();
                        timing["decode_ms"] = elapsed(decode_begin);
                        if (world.size() < configuration.minimum_points) {
                            throw std::runtime_error(
                                "insufficient_cloud_payload");
                        }
                        const Vec base =
                            position + rotation_matrix * offset;
                        const double r00 = rotation_matrix(0, 0);
                        const double r10 = rotation_matrix(1, 0);
                        const double yaw_norm = std::hypot(r00, r10);
                        const double cosine = r00 / yaw_norm;
                        const double sine = r10 / yaw_norm;
                        const height::BasePose pose{
                            base.x(), base.y(), base.z(),
                            std::atan2(sine, cosine), cosine, sine};
                        const auto grid_begin = Clock::now();
                        const auto result = grid.Update(
                            acquisition, world.data(), world.size(), pose, 1);
                        timing["grid_ms"] = elapsed(grid_begin);
                        if (height::SkipRoiFrame(result)) {
                            throw RoiFrameSkipped{};
                        }
                        if (!result.processing_ok()) {
                            throw std::runtime_error(
                                height::StatusName(result.status));
                        }
                        packet["flat_reach_scan"]=m20::flat_scan70395::FromGrid(result.heights,result.observed_stamps,acquisition,timeout);
                        packet["features"] = result.selection.features;
                        packet["detected_features"] = result.selection.features;
                        packet["source_valid"] = true;
                        packet["processing_ok"] = true;
                        const bool has_edge =
                            result.selection.features[0] ||
                            result.selection.features[3];
                        packet["observation_status"] = has_edge
                            ? "stairs_detected"
                            : "no_stairs_detected";
                        packet["reason"] = has_edge
                            ? "model_height_grid_measured_edges"
                            : "no_stairs_detected";
                        packet["detection_detail"] = has_edge
                            ? "model_height_grid_2s_s15_z04"
                            : "no_model_height_grid_edge";
                        packet["perception_status"] =
                            "model_height_grid_2s_s15_z04";
                        packet["support_phase"] = has_edge
                            ? "surface_layers_observed"
                            : "surface_no_selected_edge";
                        packet["point_memory"] = height::MemoryEvidence(result, acquisition, seq, epoch);
                        packet["raw_physical_observation"] = {
                            {"features", result.selection.features},
                            {"surface_cells", result.diagnostics.populated_cells},
                            {"support_samples", result.diagnostics.support_samples},
                            {"retained_scans", result.diagnostics.retained_scans},
                            {"retained_points", result.diagnostics.retained_points},
                            {"rejected_clusters", result.diagnostics.rejected_clusters},
                            {"oldest_retained_stamp_s",
                             result.diagnostics.oldest_retained_stamp_s},
                            {"newest_retained_stamp_s",
                             result.diagnostics.newest_retained_stamp_s},
                            {"world_generation", result.world_generation},
                        };
                        if (!m20::v11::IsValidFeature(
                                result.selection.features,
                                height::FeatureMode::SignedEdges)) {
                            throw std::runtime_error(
                                "invalid_height_grid_feature");
                        }
                        timing["semantic_ms"] = 0;
                        timing["end_age_ms"] = (wall() - acquisition) * 1000;
                        require_fresh_source(
                            wall() - acquisition, timeout,
                            ExpiryPhase::AfterCompute);
                    } catch (const RoiFrameSkipped&) {
                        skip_packet = true;
                        ++roi_skipped;
                        packet["reason"] = "roi_budget_exceeded_frame_skipped";
                    } catch (const SourceExpired& error) {
                        ++expired;
                        packet["perception_status"] = "invalid_source";
                        packet["source_valid"] = false;
                        packet["processing_ok"] = false;
                        packet["observation_status"] = "invalid";
                        packet["features"] = Features{};
                        packet["detected_features"] = Features{};
                        packet["reason"] = error.what();
                    } catch (const std::exception& error) {
                        const std::string failure = error.what();
                        if (failure == "registered_publisher" ||
                            failure == "registered_publisher_gid" ||
                            failure == "atomic_frame_stamp" ||
                            failure == source_identity.reason()) grid.Reset(1);
                        packet["perception_status"] = "invalid_source";
                        packet["source_valid"] = false;
                        packet["processing_ok"] = false;
                        packet["observation_status"] = "invalid";
                        packet["features"] = Features{};
                        packet["detected_features"] = Features{};
                        packet["reason"] = error.what();
                    }
                    timing["compute_ms"] = elapsed(begin);
                    timing["source_valid"] = packet["source_valid"];
                    timing["reason"] = packet["reason"];
                    timing["frame_skipped"] = skip_packet;
                    if (packet["source_valid"].get<bool>()) {
                        ++healthy;
                        if (packet["features"][0] != 0 ||
                            packet["features"][3] != 0) {
                            ++nonzero;
                        } else {
                            ++zero;
                        }
                    }
                    const auto send = Clock::now();
                    if (!skip_packet) {
                        wire << packet.dump() << std::endl;
                        ++published;
                    }
                    timing["pipe_ms"] = elapsed(send);
                    auto trace_row = TimingTrace::row();
                    trace_row.v[Wall] =
                        acquisition +
                        timing["entry_age_ms"].get<double>() / 1000.;
                    trace_row.v[Mono] =
                        std::chrono::duration<double>(
                            begin.time_since_epoch()).count();
                    trace_row.v[Stamp] = acquisition;
                    trace_row.v[SourceSeq] = seq;
                    trace_row.v[Age] =
                        timing["entry_age_ms"].get<double>() / 1000.;
                    trace_row.v[Compute] =
                        timing["compute_ms"].get<double>() / 1000.;
                    trace_row.v[PublishGap] =
                        timing["receipt_gap_ms"].get<double>() / 1000.;
                    trace_row.v[Wait] =
                        timing["entry_age_ms"].get<double>() / 1000.;
                    trace_row.v[Extra] =
                        timing["pipe_ms"].get<double>() / 1000.;
                    trace_row.v[Valid] =
                        packet["source_valid"].get<bool>() ? 1 : 0;
                    trace_row.v[Kind] = 2;
                    trace.put(
                        trace_row,
                        packet["reason"].get<std::string>());
                    for (const char* key : {
                             "receipt_gap_ms", "entry_age_ms", "end_age_ms",
                             "grid_ms", "compute_ms", "pipe_ms"}) {
                        if (timing.contains(key)) {
                            maxima[key] = std::max(
                                maxima.value(key, 0.),
                                timing[key].get<double>());
                        }
                    }
                    if (diagnostics && event_count < 1000 &&
                        (!packet["source_valid"].get<bool>() ||
                         timing["receipt_gap_ms"].get<double>() >
                             timeout * 500 ||
                         timing["entry_age_ms"].get<double>() >
                             timeout * 500 ||
                         timing["compute_ms"].get<double>() >
                             timeout * 250)) {
                        timing["wall_s"] = wall();
                        events << timing.dump() << std::endl;
                        ++event_count;
                    }
                    if (diagnostics && rows.size() < 1500) {
                        rows.push_back(timing);
                    }
                });
        const auto start = Clock::now();
        std::ofstream(std::string(argv[7]) + ".ready.json")
            << Json({
                   {"pid", getpid()},
                   {"wall_s", wall()},
                   {"domain", 87},
                   {"reader", "model_height_grid"},
               }).dump()
            << '\n';
        while (rclcpp::ok() &&
               (seconds == 0 || elapsed(start) < seconds * 1000)) {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        rclcpp::shutdown();
        Json result = {
            {"scope", "persistent C++ model-height-grid reader; no motor commands"},
            {"received", received},
            {"published", published},
            {"roi_skipped", roi_skipped},
            {"processing_roi", {
                {"frame", "base_link_yaw"},
                {"x_min_m", height::ModelHeightGrid::kRoiXMinimum},
                {"x_max_m", height::ModelHeightGrid::kRoiXMaximum},
                {"half_width_m", height::ModelHeightGrid::kRoiHalfWidth},
            }},
            {"nonzero", nonzero},
            {"healthy", healthy},
            {"healthy_zero", zero},
            {"expired", expired},
            {"timing_rows", rows},
            {"timing_max_ms", maxima},
            {"diagnostic_events", event_count},
            {"motor_commands", 0},
            {"policy_input", false},
            {"elapsed_s", elapsed(start) / 1000},
        };
        std::ofstream output(argv[7]);
        output << result.dump(2) << '\n';
        return output.good() ? 0 : 1;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
