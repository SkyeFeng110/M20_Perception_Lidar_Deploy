#include "staircase_packet.hpp"
#include <iostream>
#include <stdexcept>

using m20::staircase::PacketGate;
static void check(bool ok, const char* name) {
    if (!ok) throw std::runtime_error(name);
}
int main() {
    using nlohmann::json;
    json p = {{"schema",1},{"source","gos_staircase"},
        {"contract","v11_signed_edges_v2"},{"layout","B1,signedH1,D1,B2,signedH2,D2"},
        {"frame","gos_odom"},{"valid",true},{"policy_input",true},
        {"extrinsic_verified",true},{"height_verified",true},{"tracker_applied",true},
        {"flat_verified",false},{"epoch","epoch-A"},{"source_seq",1u},
        {"publish_seq",1u},{"source_stamp_s",1000.},
        {"features",{1.,.15,.4,1.,.15,.7}}};
    const std::string contract = "v11_signed_edges_v2";
    auto accept = [&](PacketGate& g, const json& v, double wall=1000.1, double mono=10.) {
        return g.Accept(v.dump(), contract, wall, mono, .3);
    };
    PacketGate gate;
    check(accept(gate,p),"positive");
    check(gate.Valid(10.19) && !gate.Valid(10.21),"deadline");
    check(!accept(gate,p),"duplicate output");
    p["publish_seq"]=2u;
    check(accept(gate,p,1000.2,10.1),"fresh repeat");
    p["publish_seq"]=3u;
    check(!accept(gate,p,1000.1,10.21),"wall rollback cannot rejuvenate old source");
    p["source_seq"]=2u;p["publish_seq"]=4u;p["source_stamp_s"]=1000.25;
    check(accept(gate,p,1000.3,10.25),"next scan");
    auto q=p;q["epoch"]="epoch-B";
    check(!accept(gate,q,1000.3,10.25),"restart refused");
    int rejected=0;
    auto reject=[&](json bad){PacketGate g;check(!accept(g,bad,1000.3,10.25),"negative accepted");++rejected;};
    q=p;q["source_stamp_s"]=999.;reject(q);
    q=p;q["source_stamp_s"]=1001.;reject(q);
    q=p;q["contract"]="v11_signed_edges_rear_axle_v3";reject(q);
    q=p;q["features"]={0.,0.,0.,0.,0.,0.};reject(q);
    q["flat_verified"]=true;PacketGate flat;check(accept(flat,q,1000.3,10.25),"verified flat");
    q["flat_verified"]=false;q["source_valid"]=true;q["processing_ok"]=true;q["observation_status"]="no_stairs_detected";
    q["extrinsic_verified"]=false;q["height_verified"]=false;PacketGate healthy_zero;
    check(accept(healthy_zero,q,1000.3,10.25),"healthy zero without invented stair geometry calibration");
    q["processing_ok"]=false;reject(q);
    q=p;q["extrinsic_verified"]=false;q["height_verified"]=false;PacketGate uncommissioned;
    check(accept(uncommissioned,q,1000.3,10.25),"calibration flags do not block valid nonzero edges");
    check(uncommissioned.Feature()[0]==1,"uncommissioned edge stays nonzero");
    for(auto key:{"valid","policy_input","tracker_applied"}) {
        q=p;q[key]=false;reject(q);q=p;q[key]="true";reject(q);
    }
    for(auto values:{json{.5,.15,.4,1.,.15,.7},json{0.,.15,.4,0.,0.,0.},
        json{1.,.3,.4,0.,0.,0.},json{1.,.15,.4,1.,-.15,.7},
        json{1.,.15,.4,1.,.15,.5},json{1.,.15,1.3,0.,0.,0.}}) {
        q=p;q["features"]=values;reject(q);
    }
    q=p;q["source_seq"]=2.5;reject(q);
    q=p;q["features"][1]=nullptr;reject(q);
    check(!gate.Accept("{",contract,1000.3,10.25,.3),"malformed JSON");
    check(!gate.Valid(10.25),"invalid packet clears validity");
    q=p;q["source_seq"]=1u;q["publish_seq"]=5u;
    check(!accept(gate,q,1000.3,10.25),"older scan");
    std::cout << "PASS staircase packet positives, " << rejected
              << " invalid inputs, deadline/repeat/restart/order checks\n";
}
