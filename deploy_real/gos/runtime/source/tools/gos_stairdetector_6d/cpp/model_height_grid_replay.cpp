#include "json.hpp"
#ifndef MODEL_HEIGHT_GRID_HEADER
#define MODEL_HEIGHT_GRID_HEADER "model_height_grid.hpp"
#endif
#include MODEL_HEIGHT_GRID_HEADER
#include "height_grid_memory.hpp"
#include "direct_policy_packet.hpp"
#include "v11_observation_bundle.hpp"

#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

namespace {

using Json = nlohmann::json;
using gos6d::height::BasePose;
using gos6d::height::FeatureMode;
using gos6d::height::ModelHeightGrid;
using gos6d::height::WorldPoint;

Json Timing(std::vector<double> values) {
    if (values.empty()) {
        throw std::runtime_error("empty timing");
    }
    std::sort(values.begin(), values.end());
    return {
        {"calls", values.size()},
        {"p50_ms", values[values.size() / 2]},
        {"p95_ms", values[(values.size() - 1) * 95 / 100]},
        {"max_ms", values.back()},
    };
}

std::vector<WorldPoint> Points(const Json& values) {
    std::vector<WorldPoint> points;
    points.reserve(values.size());
    for (const auto& value : values) {
        if (!value.is_array() || value.size() != 3) {
            throw std::runtime_error("xyz_world layout");
        }
        points.push_back({
            value[0].get<double>(),
            value[1].get<double>(),
            value[2].get<double>(),
        });
    }
    return points;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 4 || argc > 6) {
            throw std::runtime_error("INPUT_JSON OUTPUT_JSON GRIDS_0_OR_1 [latest|merge|single] [PROFILE_JSON]");
        }
        Json input;
        std::ifstream source(argv[1]);
        source >> input;
        if (!source.good() && !source.eof()) {
            throw std::runtime_error("input read");
        }
        if (!input.is_array()) {
            throw std::runtime_error("surface frame array required");
        }
        const bool emit_grids = std::stoi(argv[3]) != 0;
        const std::string fusion = argc >= 5 ? argv[4] : "latest";
        Json profile;
        if (argc == 6) {
            std::ifstream profile_file(argv[5]);
            profile_file >> profile;
            if (fusion != "latest") throw std::runtime_error("contract replay requires latest map");
        }
        std::unique_ptr<gos6d::DirectPolicyPacket> sender;
        if (argc == 6) sender = std::make_unique<gos6d::DirectPolicyPacket>(profile);
        m20::staircase::PacketGate aos;
        m20::v11::ObservationBundle bundle;
        std::size_t bundle_ticks = 0;
        std::size_t admitted = 0, received = 0, lease_zeroed = 0;
        if (fusion != "latest" && fusion != "merge" && fusion != "single") {
            throw std::runtime_error("unknown fusion mode");
        }
        ModelHeightGrid map(FeatureMode::SignedEdges,
            fusion == "single" ? 0 : ModelHeightGrid::kMaximumHistorySeconds,
            fusion == "merge" ? gos6d::height::HistoryMode::MergePoints :
                                gos6d::height::HistoryMode::LatestObservedFineCell,
            sender ? profile.at("source_timeout_s").get<double>() : 0.);
        Json rows = Json::array();
        std::vector<double> timings;
        std::size_t nonzero = 0;
        std::size_t two = 0;
        for (std::size_t index = 0; index < input.size(); ++index) {
            const auto& frame = input[index];
            const auto base = frame.at("base_world_xyz_m").get<std::array<double, 3>>();
            const auto q =
                frame.at("quaternion_xyzw").get<std::array<double, 4>>();
            const double qx = q[0], qy = q[1], qz = q[2], qw = q[3];
            const double r00 = 1 - 2 * (qy * qy + qz * qz);
            const double r10 = 2 * (qx * qy + qz * qw);
            const double norm = std::hypot(r00, r10);
            const double cosine = r00 / norm;
            const double sine = r10 / norm;
            const double yaw = std::atan2(sine, cosine);
            const BasePose pose{
                base[0], base[1], base[2], yaw, cosine, sine,
            };
            const auto points = Points(frame.at("xyz_world"));
            const double stamp = frame.at("receipt").at("source_stamp_s").get<double>();
            const auto begin = std::chrono::steady_clock::now();
            const auto result = map.Update(stamp, points.data(), points.size(), pose, 1);
            const double elapsed = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - begin).count();
            timings.push_back(elapsed);
            if (!result.processing_ok()) {
                throw std::runtime_error(
                    std::string("height-grid update: ") +
                    gos6d::height::StatusName(result.status) +
                    " frame=" + std::to_string(index));
            }
            if (result.selection.features[0]) {
                ++nonzero;
            }
            if (result.selection.features[3]) {
                ++two;
            }
            Json row = {
                {"index", index},
                {"file", frame.at("receipt").at("file")},
                {"source_stamp_s", stamp},
                {"base_world_xyz_m", base},
                {"yaw_rad", pose.yaw},
                {"features", result.selection.features},
                {"status", gos6d::height::StatusName(result.status)},
                {"input_points", result.diagnostics.input_points},
                {"roi_points", result.diagnostics.roi_points},
                {"retained_scans", result.diagnostics.retained_scans},
                {"retained_points", result.diagnostics.retained_points},
                {"surface_cells", result.diagnostics.populated_cells},
                {"support_samples", result.diagnostics.support_samples},
                {"rejected_clusters", result.diagnostics.rejected_clusters},
                {"current_samples", result.diagnostics.current_samples},
                {"history_samples", result.diagnostics.history_samples},
                {"oldest_retained_stamp_s", result.diagnostics.oldest_retained_stamp_s},
                {"geometry_expires_stamp_s", result.geometry_expires_stamp_s},
                {"elapsed_ms", elapsed},
            };
            if (sender) {
                const auto seq = static_cast<std::uint64_t>(index + 1);
                Json packet = {{"schema",1},{"source","gos_staircase"},
                    {"contract","v11_signed_edges_v2"},{"layout","B1,signedH1,D1,B2,signedH2,D2"},
                    {"frame","gos_odom"},{"epoch","height_grid_replay"},
                    {"source_seq",seq},{"source_stamp_s",stamp},{"source_valid",true},
                    {"processing_ok",true},{"observation_status",result.selection.features[0] ? "stairs_detected" : "no_stairs_detected"},
                    {"features",result.selection.features},{"valid",false},{"policy_input",false},
                    {"fixture",false},{"tracker_applied",false},{"extrinsic_verified",false},
                    {"height_verified",false},{"flat_verified",false},
                    {"point_memory",gos6d::height::MemoryEvidence(result,stamp,seq,"height_grid_replay")}};
                const double steady = stamp - input[0]["receipt"]["source_stamp_s"].get<double>() + 10.;
                const bool accepted = sender->ingest(packet,stamp+.001,steady);
                const auto formal = sender->packet(stamp+.001,steady);
                const auto current = formal.at("current");
                if (!bundle.Accept(formal,stamp+.001,steady) || !bundle.Read(steady).valid)
                    throw std::runtime_error("bundle reject: "+bundle.Error());
                ++bundle_ticks;
                const bool consumed = aos.Accept(current.dump(),"v11_signed_edges_v2",stamp+.001,steady,profile.at("source_timeout_s"));
                admitted += accepted;
                received += consumed;
                if (!accepted || !consumed) throw std::runtime_error("contract replay reject frame="+std::to_string(index)+" packet="+current.dump());
                if (aos.Feature()!=result.selection.features) {
                    if (aos.Feature()!=m20::v11::Feature{}) throw std::runtime_error("unexpected feature mutation");
                    ++lease_zeroed;
                }
                row["consumer_features"] = aos.Feature();
                row["point_memory"] = packet["point_memory"];
                const double next_stamp = index+1<input.size() ? input[index+1]["receipt"]["source_stamp_s"].get<double>() : stamp+.3;
                for (double offset=.02; offset<.29 && stamp+offset<next_stamp; offset+=.02) {
                    const auto repeat = sender->packet(stamp+offset,steady+offset-.001);
                    if (!bundle.Accept(repeat,stamp+offset,steady+offset-.001) ||
                        !bundle.Read(steady+offset-.001).valid)
                        throw std::runtime_error("bundle repeat reject: "+bundle.Error());
                    ++bundle_ticks;
                }
            }
            if (emit_grids) {
                Json heights = Json::array();
                Json support = Json::array();
                Json span = Json::array();
                for (std::size_t cell = 0; cell < ModelHeightGrid::kCells; ++cell) {
                    heights.push_back(std::isfinite(result.heights[cell])
                        ? Json(result.heights[cell]) : Json());
                    support.push_back(result.support[cell]);
                    span.push_back(std::isfinite(result.span[cell])
                        ? Json(result.span[cell]) : Json());
                }
                row["heights"] = std::move(heights);
                row["support"] = std::move(support);
                row["span"] = std::move(span);
            }
            rows.push_back(std::move(row));
        }
        Json output = {
            {"scope", sender ? "offline map/sender/AOS validators; simulated receipt clocks; no ROS, inference or motor commands" : "offline model-height-grid replay; no ROS publication, policy admission, or motor commands"},
            {"feature_contract", "v11_signed_edges_v2"},
            {"fusion_mode", fusion},
            {"grid", {
                {"rows", ModelHeightGrid::kRows},
                {"columns", ModelHeightGrid::kColumns},
                {"x_min_m", ModelHeightGrid::kXMinimum},
                {"y_min_m", ModelHeightGrid::kYMinimum},
                {"spacing_m", ModelHeightGrid::kSpacing},
            }},
            {"parameters", {
                {"history_seconds", fusion == "single" ? 0 : ModelHeightGrid::kMaximumHistorySeconds},
                {"height_cluster_tolerance_m", ModelHeightGrid::kHeightClusterTolerance},
                {"minimum_support", ModelHeightGrid::kMinimumSupport},
            }},
            {"summary", {
                {"frames", rows.size()},
                {"nonzero", nonzero},
                {"two_risers", two},
                {"sender_admitted", admitted},
                {"aos_accepted", received},
                {"lease_zeroed", lease_zeroed},
                {"bundle_ticks", bundle_ticks},
            }},
            {"timing", Timing(timings)},
            {"scan_storage_budget_bytes", ModelHeightGrid::StorageBudgetBytes()},
            {"rows", std::move(rows)},
        };
        std::ofstream destination(argv[2]);
        destination << output.dump(2) << '\n';
        if (!destination.good()) {
            throw std::runtime_error("output write");
        }
        std::cout << output["summary"].dump()
                  << " timing=" << output["timing"].dump() << '\n';
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "MODEL_HEIGHT_GRID_REPLAY_FAIL " << error.what() << '\n';
        return 1;
    }
}
