#pragma once
namespace m20capture {
struct Window {
    double start, duration, trigger = -1.;
    bool on_motion;
    bool active(double now) const {
        return on_motion ? (trigger < 0 ? now-start < 600. : now-trigger < duration)
                         : now-start < duration;
    }
    bool observe(double now, bool motion) {
        if (on_motion && trigger < 0 && motion && active(now)) {
            trigger = now; return true;
        }
        return false;
    }
};
}
