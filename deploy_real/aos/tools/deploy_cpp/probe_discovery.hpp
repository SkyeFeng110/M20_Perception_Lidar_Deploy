#pragma once
#include <cstddef>
namespace m20probe {
enum class Identity { Waiting, Ready, Conflict };
inline Identity classify(std::size_t commands, std::size_t states,
                         bool bare_command, bool same_participant) {
    if (commands > 1 || states > 1 || (commands && !bare_command))
        return Identity::Conflict;
    if (!states) return Identity::Waiting;
    if (commands && !same_participant) return Identity::Conflict;
    return Identity::Ready;
}
struct Discovery {
    static constexpr double minimum_warmup_s = 2.;
    static constexpr double discovery_deadline_s = 5.;
    static constexpr double observation_s = 8.;
    double ready_at = -1.;
    bool failed = false;
    const char* reason = "waiting_for_discovery";
    // Only missing endpoints during initial discovery may wait. Conflicts,
    // missing endpoints after admission, and expiry never recover in this run.
    bool observe(double elapsed, Identity identity) {
        if (failed) return false;
        if (identity == Identity::Conflict ||
            (ready_at >= 0 && identity != Identity::Ready)) {
            failed = true; reason = "command_or_state_publisher_identity";
        } else if (ready_at < 0) {
            if (elapsed > discovery_deadline_s ||
                (elapsed >= discovery_deadline_s && identity != Identity::Ready)) {
                failed = true; reason = "publisher_discovery_timeout";
            } else if (identity == Identity::Ready && elapsed >= minimum_warmup_s) {
                ready_at = elapsed; reason = "ok"; return true;
            }
        }
        return false;
    }
    bool complete(double elapsed) const {
        return !failed && ready_at >= 0 && elapsed - ready_at >= observation_s;
    }
};
}
