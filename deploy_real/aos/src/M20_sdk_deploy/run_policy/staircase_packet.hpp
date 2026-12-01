#pragma once
#include "json.hpp"
#include "m20_flat_reach_scan.hpp"
#include "v11_source_identity.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>

namespace m20 { namespace staircase {
// Independent of ROS and joint publishers. The same validator is used by
// the read-only probe and the hardware callback.
class PacketGate {
public:
    bool Accept(const std::string& wire, const std::string& contract,
                double wall_now, double steady_now, double timeout) {
        valid_ = false;
        reason_ = "invalid_packet";
        try {
            if (wire.size() > 16384 || !std::isfinite(wall_now) ||
                !std::isfinite(steady_now) || !(timeout > 0 && timeout <= .5))
                return false;
            const auto p = nlohmann::json::parse(wire);
            if (p.at("schema") != 1 || p.at("source") != "gos_staircase" ||
                p.at("contract") != contract ||
                (contract != "v11_signed_edges_v2" &&
                 contract != "v11_signed_edges_rear_axle_v3") ||
                p.at("layout") != "B1,signedH1,D1,B2,signedH2,D2" ||
                p.at("frame") != "gos_odom") return false;
            for (const char* key : {"valid", "policy_input", "tracker_applied"}) {
                if (!p.at(key).is_boolean() || !p.at(key).get<bool>()) {
                    reason_ = std::string("not_ready:") + key;
                    return false;
                }
            }
            const auto epoch = p.at("epoch").get<std::string>();
            if (epoch.empty() || epoch.size() > 128) return false;
            if (!epoch_.empty() && epoch != epoch_) {
                reason_ = "source_restart_requires_explicit_reset";
                return false;
            }
            for (const char* key : {"source_seq", "publish_seq"})
                if (!p.at(key).is_number_unsigned()) return false;
            const auto source_seq = p.at("source_seq").get<std::uint64_t>();
            const auto publish_seq = p.at("publish_seq").get<std::uint64_t>();
            const double stamp = p.at("source_stamp_s").get<double>();
            if (!source_seq || !publish_seq || !std::isfinite(stamp) || stamp <= 0)
                return false;
            const double age = wall_now - stamp;
            if (age < -.05 || age > timeout) {
                reason_ = "source_time_outside_window";
                return false;
            }
            if (!epoch_.empty() && (publish_seq <= publish_seq_ ||
                source_seq < source_seq_ || stamp < source_stamp_ ||
                (source_seq == source_seq_ && stamp != source_stamp_) ||
                (source_seq > source_seq_ && stamp <= source_stamp_))) {
                reason_ = "duplicate_or_reordered";
                return false;
            }
            std::array<float, 6> feature{};
            const auto f = p.at("features");
            if (!f.is_array() || f.size() != 6) return false;
            for (int i = 0; i < 6; ++i) {
                if (!f[i].is_number()) return false;
                const double v = f[i].get<double>();
                if (!std::isfinite(v)) return false;
                feature[i] = static_cast<float>(v);
                if (!std::isfinite(feature[i])) return false;
            }
            for (int i : {0, 3}) {
                if (feature[i] != 0 && feature[i] != 1) return false;
                if (feature[i] == 0 && (feature[i+1] != 0 || feature[i+2] != 0))
                    return false;
                if (feature[i] == 1 && (std::abs(feature[i+1]) < .048F ||
                    std::abs(feature[i+1]) > .232F || feature[i+2] < .02F))
                    return false;
            }
            if (feature[0] == 1 && feature[2] > 1.20F) return false;
            if (feature[3] == 1 && (feature[0] != 1 ||
                feature[5] <= feature[2] + .15F ||
                (feature[1] > 0) != (feature[4] > 0))) return false;
            const bool zero = feature[0] == 0 && feature[3] == 0;
            const auto flag = [&](const char* key) {
                return p.contains(key) && p[key].is_boolean() && p[key].get<bool>();
            };
            const bool processed_no_stairs = zero && flag("source_valid") &&
                flag("processing_ok") && p.contains("observation_status") &&
                p["observation_status"].is_string() &&
                p["observation_status"] == "no_stairs_detected";
            // Zero is a valid detector result, not proof of a physical flat plane.
            // No height/distance values are consumed in this branch. Preserve the
            // previous verified-flat contract for existing producers as well.
            if (zero && !processed_no_stairs && !flag("flat_verified")) {
                reason_ = "zero_without_processed_observation";
                return false;
            }
            // Calibration flags describe measurement provenance. They do not
            // veto an otherwise valid current observation (zero or nonzero).
            // Repeated output ticks may advance tracker delay, but never extend
            // the source deadline, including if the wall clock moves backwards.
            const double proposed_deadline = steady_now + timeout - std::max(0., age);
            if (!epoch_.empty() && source_seq == source_seq_)
                deadline_ = std::min(deadline_, proposed_deadline);
            else deadline_ = proposed_deadline;
            if (steady_now > deadline_) { reason_ = "source_timeout"; return false; }
            auto flat_scan = m20::flat_scan70395::Read(p);
            flat_scan.deadline=steady_now+flat_scan.deadline-wall_now;
            if(source_seq_==source_seq)flat_scan.deadline=std::min(flat_scan_.deadline,flat_scan.deadline);
            flat_scan_=flat_scan;
            epoch_ = epoch; source_seq_ = source_seq; publish_seq_ = publish_seq;
            source_stamp_ = stamp; feature_ = feature; valid_ = true;
            reason_ = "ok";
            identity_ = {};
            std::copy(epoch.begin(),epoch.end(),identity_.epoch.begin());
            identity_.source_seq=source_seq;identity_.publish_seq=publish_seq;
            identity_.source_stamp_s=stamp;identity_.receipt_mono_s=steady_now;
            return true;
        } catch (const std::exception&) { return false; }
    }
    bool Valid(double steady_now) const {
        return valid_ && std::isfinite(steady_now) && steady_now <= deadline_;
    }
    m20::flat_scan70395::View FlatScan(double mono) const { auto out=flat_scan_;if(mono>=out.deadline)out.flat=false;return out; }
    const std::array<float, 6>& Feature() const { return feature_; }
    const std::string& Reason() const { return reason_; }
    const v11::SourceIdentity& Identity() const { return identity_; }
    double Remaining(double steady_now) const { return deadline_ - steady_now; }
private:
    std::array<float, 6> feature_{};
    std::string epoch_, reason_ = "waiting_for_packet";
    std::uint64_t source_seq_ = 0, publish_seq_ = 0;
    double source_stamp_ = 0, deadline_ = 0;
    v11::SourceIdentity identity_{};
    bool valid_ = false;
    m20::flat_scan70395::View flat_scan_{};
};
}}  // namespace m20::staircase
