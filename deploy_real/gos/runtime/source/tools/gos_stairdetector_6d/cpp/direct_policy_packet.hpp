#pragma once
// Direct measured edges -> existing actor tracker -> production wire contract.
// This does not commission calibration or turn an unknown scan into flat ground.
#include "geometry.hpp"
#include "v11_riser_extractor.hpp"
#include "staircase_packet.hpp"
#include "point_memory_admission.hpp"
namespace gos6d {
class DirectPolicyPacket {
    Json profile_, source_;
    m20::v11::FeatureTracker tracker_;
    m20::staircase::PacketGate gate_;
    m20::v11::Feature detected_{};
    m20::v11::Feature tracker_input_{};
    m20::v11::Feature held_{};
    double hold_s_=0, held_until_=0, held_stamp_=0, held_expiry_stamp_=0;
    int wire_schema_=1;
    double memory_expiry_=0,held_memory_expiry_=0;Json held_memory_=nullptr;
    uint64_t held_seq_=0;
    std::string epoch_, reason_="waiting_for_source", edge_rejection_;
    std::string candidate_filter_reason_;
    uint64_t seq_=0, publish_seq_=0;
    double stamp_=0, deadline_=0;
    bool usable_=false, fresh_=false, restart_=false;
    static bool flag(const Json& p,const char* key,bool value) {
        return p.contains(key)&&p[key].is_boolean()&&p[key].get<bool>()==value;
    }
    void invalidate(const std::string& reason) {
        held_.fill(0);held_until_=0;held_stamp_=0;held_seq_=0;held_expiry_stamp_=0;
        memory_expiry_=0;held_memory_expiry_=0;held_memory_=nullptr;
        usable_=false;fresh_=false;detected_.fill(0);tracker_input_.fill(0);tracker_.Reset();reason_=reason;edge_rejection_.clear();candidate_filter_reason_.clear();
    }
public:
    void invalidate_source(const std::string& reason) { invalidate(reason); }
    explicit DirectPolicyPacket(Json profile):profile_(std::move(profile)) {
        const double t=profile_.at("source_timeout_s"),period=profile_.at("publish_period_s");
        hold_s_=profile_.value("stair_hold_s",0.);
        wire_schema_=profile_.value("wire_schema",1);
        if((wire_schema_!=1&&wire_schema_!=2)||(wire_schema_==2&&hold_s_!=.2))
            throw std::invalid_argument("schema 2 requires the 200ms observation bundle");
        if(!std::isfinite(hold_s_)||(hold_s_!=0.&&hold_s_!=.2))
            throw std::invalid_argument("stair hold must be disabled or 200ms");
        if(profile_.at("contract")!="v11_signed_edges_v2"||profile_.at("frame")!="gos_odom"||
           !std::isfinite(t)||t<=0||t>.3||!std::isfinite(period)||period!=.02)
            throw std::invalid_argument("direct policy profile contract/timing");
    }
    bool ingest(const Json& p,double wall,double mono) {
        try {
            if(restart_)throw std::runtime_error("source_restart_requires_explicit_reset");
            if(!std::isfinite(wall)||!std::isfinite(mono))throw std::runtime_error("invalid_clock");
            if(p.at("schema")!=1||p.at("source")!="gos_staircase"||p.at("contract")!="v11_signed_edges_v2"||
               p.at("layout")!="B1,signedH1,D1,B2,signedH2,D2"||p.at("frame")!="gos_odom")
                throw std::runtime_error("direct_source_contract");
            for(const char* k:{"valid","policy_input","fixture","tracker_applied","extrinsic_verified","height_verified","flat_verified"})
                if(!flag(p,k,false))throw std::runtime_error("unexpected_direct_source_flags");
            if(!p.at("epoch").is_string()||!p.at("source_seq").is_number_unsigned()||
               !p.at("source_stamp_s").is_number()||!p.at("source_valid").is_boolean())
                throw std::runtime_error("source_identity_shape");
            const auto epoch=p.at("epoch").get<std::string>();const auto seq=p.at("source_seq").get<uint64_t>();
            const double stamp=p.at("source_stamp_s");
            if(epoch.empty()||epoch.size()>128||seq==0||!std::isfinite(stamp)||stamp<=0)
                throw std::runtime_error("source_identity_shape");
            if(!epoch_.empty()&&epoch!=epoch_){restart_=true;throw std::runtime_error("source_restart_requires_explicit_reset");}
            if(seq<=seq_||stamp<=stamp_)throw std::runtime_error("duplicate_or_reordered_source");
            const double memory_expiry=point_memory::evidence_deadline(p,profile_,wall);
            const auto& f=p.at("features");if(!f.is_array()||f.size()!=6)throw std::runtime_error("feature_shape");
            m20::v11::Feature features{};
            for(int i=0;i<6;++i){if(!f[i].is_number()||!std::isfinite(f[i].get<double>()))throw std::runtime_error("nonfinite_feature");features[i]=f[i].get<float>();if(!std::isfinite(features[i]))throw std::runtime_error("feature_overflow");}
            for(int i:{0,3})if((features[i]!=0&&features[i]!=1)||(features[i]==0&&(features[i+1]!=0||features[i+2]!=0)))throw std::runtime_error("feature_mask");
            if(p.at("source_valid")==false&&features!=m20::v11::Feature{})throw std::runtime_error("invalid_nonzero_source");
            if(usable_&&(mono>=deadline_||wall-stamp_<-.05||wall-stamp_>=profile_.at("source_timeout_s").get<double>()))invalidate("source_timeout");
            epoch_=epoch;seq_=seq;stamp_=stamp;source_=p;memory_expiry_=memory_expiry;
            // A schema-2 current measurement must stay immutable throughout its
            // source window. Reject a shorter history lease before first publication,
            // rather than changing the same source ID from geometry to zero later.
            if(memory_expiry_>0&&stamp_+profile_.at("source_timeout_s").get<double>()>=memory_expiry_){
                features.fill(0);source_["features"]=features;source_["observation_status"]="no_stairs_detected";
                source_["detection_detail"]="point_memory_lease_shorter_than_source_window";
            }
            const double age=wall-stamp,timeout=profile_.at("source_timeout_s");
            deadline_=mono+timeout-std::max(0.,age);
            if(age<-.05||age>=timeout)throw std::runtime_error("source_time_outside_window");
            if(!p.at("source_valid").get<bool>()) {invalidate(p.value("reason",std::string("unknown_geometry")));return true;}
            const bool zero=features[0]==0&&features[3]==0;
            if(!flag(p,"processing_ok",true)||!p.contains("observation_status")||
               source_.at("observation_status")!=(zero?"no_stairs_detected":"stairs_detected"))
                throw std::runtime_error("processing_status_mismatch");
            // Keep a coherent B1 when a single noisy B2 violates the same pair
            // geometry enforced by the downstream actor packet gate.
            tracker_input_=features;
            candidate_filter_reason_.clear();
            if(p.contains("detection_detail")&&p["detection_detail"].is_string()&&
               p["detection_detail"]=="second actor range")
                candidate_filter_reason_="secondary_actor_range_treated_as_missing";
            if(features[3]&&(
                !features[0]||
                features[5]<=features[2]+m20::v11::RiserExtractor::kMinimumRiserSeparation||
                (features[1]>0.0F)!=(features[4]>0.0F))) {
                tracker_input_[3]=tracker_input_[4]=tracker_input_[5]=0.0F;
                candidate_filter_reason_=features[0]?
                    "incoherent_secondary_riser_treated_as_missing":
                    "orphan_secondary_riser_treated_as_missing";
            }
            // Validate the exact tuple that will enter tracking against the real consumer.
            Json check=source_;check["features"]=tracker_input_;
            const bool tracker_zero=tracker_input_[0]==0&&tracker_input_[3]==0;
            check["observation_status"]=tracker_zero?"no_stairs_detected":"stairs_detected";
            for(const char* k:{"valid","policy_input","tracker_applied","extrinsic_verified","height_verified"})check[k]=true;
            check["publish_seq"]=seq;
            m20::staircase::PacketGate raw_gate;
            edge_rejection_.clear();
            if(!raw_gate.Accept(check.dump(),"v11_signed_edges_v2",wall,mono,timeout)){
                // Structural/identity/time checks above have already passed.
                // Finite actor geometry rejection is a healthy zero observation.
                if(raw_gate.Reason()!="invalid_packet")throw std::runtime_error("raw_actor:"+raw_gate.Reason());
                edge_rejection_="actor_range";tracker_.Reset();
            }
            if(hold_s_>0&&edge_rejection_.empty()&&tracker_input_[0]!=0){
                held_=tracker_input_;held_seq_=seq_;held_stamp_=stamp_;
                // Retain a coherent measurement, never renew it on a missing scan
                // or beyond the existing source-age deadline.
                held_until_=std::min(mono+hold_s_,deadline_);
                held_expiry_stamp_=std::min(wall+hold_s_,stamp_+timeout);
                held_memory_expiry_=memory_expiry_;held_memory_=p.value("point_memory",Json(nullptr));
                if(held_memory_expiry_>0){held_until_=std::min(held_until_,mono+std::max(0.,held_memory_expiry_-wall));held_expiry_stamp_=std::min(held_expiry_stamp_,held_memory_expiry_);}
            }
            detected_=features;usable_=true;fresh_=true;reason_="ok";return true;
        }catch(const std::exception& e){invalidate(e.what());return false;}
    }
    Json packet(double wall,double mono) {
        const double timeout=profile_.at("source_timeout_s");
        if(!std::isfinite(wall)||!std::isfinite(mono)||mono>=deadline_||wall-stamp_<-.05||wall-stamp_>=timeout)
            invalidate(seq_?"source_timeout":"waiting_for_source");
        if(memory_expiry_>0&&wall>=memory_expiry_){detected_.fill(0);tracker_input_.fill(0);tracker_.Reset();}
        if(held_memory_expiry_>0&&wall>=held_memory_expiry_){held_.fill(0);held_seq_=0;held_until_=0;held_expiry_stamp_=0;held_memory_=nullptr;}
        m20::v11::Feature tracked{};
        if(hold_s_>0){
            if(usable_&&mono<held_until_&&wall-held_stamp_>=-.05&&wall-held_stamp_<timeout)tracked=held_;
            else if(wire_schema_==1) {held_.fill(0);held_seq_=0;held_stamp_=0;held_until_=0;}
        }else if(usable_&&edge_rejection_.empty())tracked=tracker_.Step(tracker_input_,fresh_);
        fresh_=false;
        const bool calibrated=profile_.value("status",std::string())=="commissioned"&&
            flag(profile_,"extrinsic_verified",true)&&flag(profile_,"height_verified",true);
        const bool raw_zero=detected_[0]==0&&detected_[3]==0;
        std::string zero_reason=edge_rejection_;
        // Calibration is diagnostic metadata, not a policy admission switch.
        if(!edge_rejection_.empty()&&hold_s_==0)tracked.fill(0);
        const bool has_edge=tracked[0]!=0||tracked[3]!=0;
        if(hold_s_>0&&has_edge)zero_reason.clear();
        if(usable_&&zero_reason.empty()&&!raw_zero&&!has_edge)zero_reason=hold_s_>0?"stair_hold_expired":"tracker_confirming";
        const bool processed_zero=usable_&&!has_edge;
        const bool ready=usable_;
        // No accepted edge means zero policy input from a healthy current scan.
        // Keep candidate diagnostics; do not certify physical flatness/calibration.
        const std::string reason=!usable_?reason_:!zero_reason.empty()?"edge_rejected_zero:"+zero_reason:processed_zero?"no_stairs_detected":"ok";
        Json out={{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},
            {"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},
            {"epoch",epoch_},{"source_seq",seq_},{"publish_seq",++publish_seq_},{"source_stamp_s",stamp_},
            {"features",tracked},{"detected_features",usable_?Json(detected_):Json(m20::v11::Feature{})},
            {"source_valid",usable_},{"processing_ok",usable_},{"observation_status",!usable_?"invalid":processed_zero?"no_stairs_detected":has_edge?"stairs_detected":"tracker_confirming"},{"valid",ready},{"policy_input",ready},{"fixture",false},
            {"extrinsic_verified",calibrated},{"height_verified",calibrated},{"flat_verified",false},
            {"tracker_applied",true},{"reason",reason},{"clock_basis","robot_ptp_not_civil_utc"},
            {"distance_reference","base_link_yaw"},{"source_kind","direct_measured_edges"},{"zero_input_reason",zero_reason}};
        if(!candidate_filter_reason_.empty())out["candidate_filter_reason"]=candidate_filter_reason_;
        auto diagnostic_string=[&](const char* key){const auto value=source_.find(key);
            return value!=source_.end()&&value->is_string()?value->get<std::string>():std::string("unspecified");};
        out["perception_status"]=usable_?diagnostic_string("perception_status"):"invalid_source";
        out["support_phase"]=diagnostic_string("support_phase");
        if(source_.contains("flat_reach_scan"))out["flat_reach_scan"]=source_.at("flat_reach_scan");
        if(source_.contains("point_memory"))out["point_memory"]=source_.at("point_memory");
        if(source_.contains("detection_detail"))out["detection_detail"]=source_.at("detection_detail");
        if(hold_s_>0){
            out["observed_source_seq"]=seq_;
            out["observed_source_stamp_s"]=stamp_;
            // The consumer must age the actual feature measurement, not the
            // newer scan that missed it. Separate diagnostics retain both IDs.
            if(has_edge){out["source_seq"]=held_seq_;out["source_stamp_s"]=held_stamp_;}
            out["temporal_filter"]="latest_coherent_6d_200ms";
            out["stair_hold_s"]=hold_s_;
            out["feature_source_seq"]=has_edge?held_seq_:0;
            out["feature_source_stamp_s"]=has_edge?held_stamp_:0.;
            out["feature_held"]=has_edge&&held_seq_!=seq_;
            out["feature_age_s"]=has_edge?std::max(0.,wall-held_stamp_):0.;
        }
        if(wire_schema_==2){
            // The current measurement stays immutable at every publish tick.
            // Expired retained geometry remains explicit until a new edge or fault.
            Json current=out;
            const auto measured=usable_&&edge_rejection_.empty()?tracker_input_:m20::v11::Feature{};
            current["features"]=measured;
            current["source_seq"]=seq_;current["source_stamp_s"]=stamp_;
            current["observation_status"]=!usable_?"invalid":measured[0]?"stairs_detected":"no_stairs_detected";
            current["reason"]=!usable_?reason_:measured[0]?"ok":"no_stairs_detected";
            if(ready&&!gate_.Accept(current.dump(),"v11_signed_edges_v2",wall,mono,timeout)){
                current["valid"]=false;current["policy_input"]=false;
                current["reason"]="consumer_gate:"+gate_.Reason();
            }
            Json retained=nullptr;
            if(usable_&&held_seq_){
                Json geometry=current;geometry.erase("flat_reach_scan");
                geometry["source_seq"]=held_seq_;geometry["source_stamp_s"]=held_stamp_;
                geometry["features"]=held_;geometry["observation_status"]="stairs_detected";
                if(!held_memory_.is_null())geometry["point_memory"]=held_memory_;
                retained={{"packet",geometry},{"expires_stamp_s",held_expiry_stamp_}};
            }
            return {{"schema",2},{"current",current},{"retained",retained}};
        }
        if(ready&&!gate_.Accept(out.dump(),"v11_signed_edges_v2",wall,mono,timeout)){
            out["valid"]=false;out["policy_input"]=false;out["reason"]="consumer_gate:"+gate_.Reason();
        }
        return out;
    }
};
}
