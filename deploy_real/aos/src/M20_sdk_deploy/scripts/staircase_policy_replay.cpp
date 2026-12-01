// Deliberately has no RobotInterface, ROS node, DDS endpoint or motor API.
#include "m20_policy_runner.hpp"
#include "v11_observation_store.hpp"
#include <fstream>
#include <iostream>

using nlohmann::json;
static json values(const VecXf& v) {
    json out = json::array();
    for (int i = 0; i < v.size(); ++i) out.push_back(v(i));
    return out;
}
static VecXf vector(const json& row, const char* key, int size) {
    const auto a = row.at(key);
    if (!a.is_array() || a.size() != size) throw std::runtime_error("bad robot state shape");
    VecXf v(size);
    for (int i = 0; i < size; ++i) v(i) = a[i].get<float>();
    if (!v.allFinite()) throw std::runtime_error("nonfinite robot state");
    return v;
}
int main(int argc, char** argv) {
    if (argc != 3 && argc != 4) {
        std::cerr << "Usage: staircase_policy_replay MODEL.onnx INPUT.jsonl [--fixture|--synthetic-6d|--recorded-6d]\n";
        return 2;
    }
    try {
        const std::string option = argc == 4 ? argv[3] : "";
        const bool allow_fixture = option == "--fixture";
        const bool synthetic_6d = option == "--synthetic-6d";
        const bool recorded_6d = option == "--recorded-6d";
        if (argc == 4 && !allow_fixture && !synthetic_6d && !recorded_6d)
            throw std::runtime_error("unknown option");
        const char* env = std::getenv("M20_V11_FEATURE_CONTRACT");
        if (!env || std::string(env) != "v11_signed_edges_v2")
            throw std::runtime_error("freeze v2 contract before replay");
        M20PolicyRunner runner("staircase_offline_replay", argv[1]);
        if (runner.GetV11ObservationDim() != 6) throw std::runtime_error("expected 63D model");
        runner.OnEnter();
        m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase);
        std::ifstream input(argv[2]);
        if (!input) throw std::runtime_error("input missing");
        std::string line; unsigned rows = 0, inferred = 0;
        while (std::getline(input, line)) {
            if (line.empty()) continue;
            const auto row = json::parse(line);
            const bool fixture = row.at("fixture").get<bool>();
            if (fixture && !allow_fixture) throw std::runtime_error("fixture requires --fixture");
            const double wall = row.at("wall_s"), mono = row.at("steady_s");
            m20::v11::ObservationSnapshot snapshot;
            bool production_admitted = false;
            std::string production_reason;
            if (synthetic_6d) {
                // Deliberately bypasses PacketGate for offline ABI testing only.
                // Production runs must use the GOS packet path and its gates.
                snapshot.valid = true;
                snapshot.reason = "offline_synthetic_6d";
                snapshot.age_seconds = 0.0f;
                snapshot.steady_deadline_seconds = mono + 0.3;
                snapshot.features.fill(0.0f);
            } else {
                const auto& packet = row.at("packet");
                if (!packet.is_object() && !packet.is_string())
                    throw std::runtime_error("packet must be JSON object or encoded JSON string");
                const std::string wire = packet.is_string()
                    ? packet.get<std::string>() : packet.dump();
                store.UpdatePacket(wire, env, wall, mono,
                                   row.at("publisher_count").get<int>() == 1);
                snapshot = store.Read(mono);
                production_admitted = snapshot.valid;
                production_reason = snapshot.reason;
                if (recorded_6d) {
                    // This executable has no motor/ROS/DDS API. A separately
                    // labelled recorded observation may exercise tensor assembly
                    // while the unchanged production gate still rejects it.
                    // Do not fabricate valid/calibration flags in the packet.
                    const auto f = vector(row, "recorded_6d", 6);
                    std::copy_n(f.data(), 6, snapshot.features.begin());
                    if (!m20::v11::IsValidFeature(snapshot.features, m20::v11::FeatureMode::SignedEdges))
                        throw std::runtime_error("invalid recorded 6D feature");
                    for (int i : {0, 3}) {
                        if ((f(i) != 0.f && f(i) != 1.f) ||
                            (f(i) == 0.f && (f(i+1) != 0.f || f(i+2) != 0.f)))
                            throw std::runtime_error("recorded 6D bit/mask mismatch");
                    }
                    snapshot.valid = true;
                    snapshot.reason = "offline_recorded_6d_only";
                    snapshot.age_seconds = 0.f;
                    snapshot.steady_deadline_seconds = mono + .3;
                }
            }
            RobotBasicState state;
            const auto r = row.at("robot");
            state.joint_pos = vector(r, "joint_pos", 16);
            state.joint_vel = vector(r, "joint_vel", 16);
            state.base_omega = vector(r, "omega", 3);
            state.base_rpy = vector(r, "rpy", 3);
            state.base_rot_mat = (Eigen::AngleAxisf(state.base_rpy(2), Vec3f::UnitZ()) *
                Eigen::AngleAxisf(state.base_rpy(1), Vec3f::UnitY()) *
                Eigen::AngleAxisf(state.base_rpy(0), Vec3f::UnitX())).toRotationMatrix();
            state.v11_observation = VecXf::Zero(6);
            for (int i = 0; i < 6; ++i) state.v11_observation(i) = snapshot.features[i];
            state.v11_valid = snapshot.valid; state.v11_age_seconds = snapshot.age_seconds;
            // Replay source time is virtual; translate only its remaining
            // lifetime to the actual steady clock used by the production runner.
            const double steady_now = std::chrono::duration<double>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            state.v11_steady_deadline_seconds = snapshot.valid
                ? steady_now + snapshot.steady_deadline_seconds - mono : 0;
            if (row.contains("fixture_delay_ms")) {
                if (!fixture || !allow_fixture) throw std::runtime_error("delay is fixture-only");
                const int delay = row.at("fixture_delay_ms").get<int>();
                if (delay < 0 || delay > 100) throw std::runtime_error("fixture delay limit");
                std::this_thread::sleep_for(std::chrono::milliseconds(delay));
            }
            const auto command = vector(row, "command", 3);
            UserCommand user{};
            user.forward_vel_scale = command(0); user.side_vel_scale = command(1);
            user.turnning_vel_scale = command(2);
            const auto action = runner.getRobotAction(state, user);
            if (!action.goal_joint_pos.allFinite() || !action.goal_joint_vel.allFinite())
                throw std::runtime_error("nonfinite mapped action");
            json result = {{"row", ++rows}, {"fixture", fixture},
                {"admitted", !recorded_6d && snapshot.valid && runner.IsV11ObservationReady(state)}, {"reason", snapshot.valid && !runner.IsV11ObservationReady(state)
                    ? "source_deadline_after_snapshot" : snapshot.reason},
                {"scope", "offline_no_motor"}};
            if (recorded_6d) {
                result["offline_inferred"] = snapshot.valid && runner.IsV11ObservationReady(state);
                result["production_packet_admitted"] = production_admitted;
                result["production_gate_reason"] = production_reason;
            }
            if (snapshot.valid && runner.IsV11ObservationReady(state)) {
                const auto obs = runner.LastObservationForDiagnostics();
                const auto raw = runner.LastRawActionForDiagnostics();
                if (obs.size() != 63 || raw.size() != 16 || !obs.allFinite() || !raw.allFinite())
                    throw std::runtime_error("invalid inference tensors");
                const bool masked = command(0) <= .05f;
                for (int i = 0; i < 6; ++i)
                    if (obs(57 + i) != (masked ? 0.f : snapshot.features[i]))
                        throw std::runtime_error("6D assembly/mask mismatch");
                result["obs63"] = values(obs); result["actions16"] = values(raw);
                ++inferred;
            } else if (!action.kp.isZero() || !action.goal_joint_vel.isZero() ||
                       (action.kd.array() <= 0).any()) {
                throw std::runtime_error("invalid source did not enter damping");
            }
            std::cout << "REPLAY_ROW " << result.dump() << '\n';
        }
        if (!rows) throw std::runtime_error("empty replay");
        std::cout << "REPLAY_DONE rows=" << rows << " inferred=" << inferred
                  << " scope=offline_no_motor\n";
    } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
