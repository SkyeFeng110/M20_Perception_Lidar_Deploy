#pragma once
#include "v11_observation_store.hpp"

namespace m20 { namespace v11 {
// Read-only commissioning guard. A later fresh packet must not erase an
// intercallback failure. Production source/geometry deadlines stay unchanged.
class PreflightHealth {
public:
    void Observe(const ObservationSnapshot& snapshot, double mono, bool unique) {
        if (!armed_) return; // Discovery before the first admitted packet.
        ++checks_;
        if (!unique) Fail("ambiguous_publisher", mono);
        else if (!snapshot.valid) Fail(snapshot.reason, mono);
    }
    void Packet(bool accepted, const ObservationSnapshot& snapshot,
                double mono, bool unique) {
        if (!accepted) Fail(snapshot.reason, mono);
        if (accepted && snapshot.valid) armed_ = true;
        Observe(snapshot, mono, unique);
    }
    bool healthy() const { return armed_ && !failed_; }
    bool failed() const { return failed_; }
    const std::string& reason() const { return reason_; }
    double first_failure_mono() const { return failure_mono_; }
    std::uint64_t checks() const { return checks_; }
private:
    void Fail(const std::string& reason, double mono) {
        if (failed_) return;
        failed_ = true;
        reason_ = reason;
        failure_mono_ = mono;
    }
    bool armed_ = false, failed_ = false;
    std::string reason_ = "not_ready";
    double failure_mono_ = 0;
    std::uint64_t checks_ = 0;
};
}}
