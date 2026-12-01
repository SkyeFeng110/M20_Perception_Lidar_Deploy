#include "probe_discovery.hpp"
#include <iostream>
#include <stdexcept>
using namespace m20probe;
static void check(bool b) { if (!b) throw std::runtime_error("discovery regression"); }
int main() {
    Discovery delayed;
    check(!delayed.observe(2., classify(0,0,false,false)) && !delayed.failed);
    check(delayed.observe(3., classify(1,1,true,true)));
    check(!delayed.complete(10.99) && delayed.complete(11.));
    Discovery absent; absent.observe(5., Identity::Waiting);
    check(absent.failed && !absent.complete(20.));
    Discovery late; late.observe(5.01, Identity::Ready); check(late.failed);
    for (auto id : {classify(2,1,true,true), classify(0,2,false,false),
                    classify(1,0,false,false), classify(1,1,true,false)}) {
        check(id == Identity::Conflict);
        Discovery d; d.observe(.1,id); d.observe(3.,Identity::Ready);
        check(d.failed && !d.complete(11.));
    }
    Discovery lost; lost.observe(2.,Identity::Ready);
    lost.observe(3.,Identity::Waiting); lost.observe(4.,Identity::Ready);
    check(lost.failed && !lost.complete(12.));
    Discovery immediate; check(!immediate.observe(.1,Identity::Ready));
    check(immediate.observe(2.,Identity::Ready) && immediate.complete(10.));
    check(classify(0,1,false,false)==Identity::Ready);
    check(classify(1,0,true,false)==Identity::Waiting);
    std::cout << "PROBE_DISCOVERY_TEST=PASS delayed/absent/late/conflict/loss/full_window\n";
}
