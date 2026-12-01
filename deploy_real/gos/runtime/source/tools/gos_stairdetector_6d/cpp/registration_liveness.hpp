#pragma once
namespace gos6d {
// Liveness only: never admits, republishes or resets perception data.
struct RegistrationLiveness {
    enum Event {None, Stalled, Recovered};
    bool stalled=false;
    Event observe(double now,double started,double last_publish,double startup,double gap){
        const bool unavailable=now-started>startup&&(last_publish<0||now-last_publish>gap);
        if(unavailable==stalled)return None;
        stalled=unavailable;return stalled?Stalled:Recovered;
    }
};
}
