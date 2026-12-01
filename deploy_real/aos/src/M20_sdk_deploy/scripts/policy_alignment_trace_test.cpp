#include "policy_alignment_trace.hpp"
#include "v11_observation_store.hpp"
#include <fstream>
#include <iostream>
#include <vector>
using J=nlohmann::json;
static int checks=0;
static void check(bool ok,const char*s){++checks;if(!ok)throw std::runtime_error(s);}
static std::vector<J> rows(const std::string&p){std::ifstream in(p);std::vector<J>r;std::string s;while(std::getline(in,s))r.push_back(J::parse(s));return r;}
int main(){try{
    const auto base="/tmp/m20_alignment_test_"+std::to_string(getpid());
    {m20::alignment::Journal j(base+".jsonl");
     m20::alignment::Event e;e.kind=m20::alignment::Kind::Packet;
     std::strcpy(e.wire,"{\"features\":[1,0.16,0.5,1,0.15,0.8]}");
     e.source.source_seq=9;e.source.publish_seq=41;e.accepted=true;
     j.put(e);
     e.kind=m20::alignment::Kind::Inference;e.inference_id=1;e.observation_built=true;
     e.obs63[57]=1;e.obs63[58]=.16;e.inferred=true;e.raw_action[0]=2;e.processed_action[0]=3;
     j.put(e);
    }
    auto r=rows(base+".jsonl");check(r.size()==4,"drain before capture_end");
    check(r[1]["packet"]["features"][0]==1,"full received GOS packet preserved");
    check(r[2]["actor_6d"][0]==1&&r[2]["raw_action16"][0]==2&&r[2]["processed_action16"][0]==3,"actor and pre/post actions distinct");
    check(r.back()["complete"]==true&&r.back()["written"]==2,"complete counters");
    bool collision=false;try{m20::alignment::Journal j(base+".jsonl");}catch(...){collision=true;}check(collision,"never overwrite an old capture");
    {m20::alignment::Journal j(base+"_cap.jsonl",2000);m20::alignment::Event e;e.kind=m20::alignment::Kind::Inference;e.observation_built=true;for(int i=0;i<50;++i)j.put(e);}
    auto cap=rows(base+"_cap.jsonl");check(cap.back()["complete"]==false&&cap.back()["io_or_limit_error"]==true,"cap cannot claim successful capture");
    m20::v11::SourceIdentity id;id.source_seq=12;
    {m20::alignment::PolicyScope s(23,id);check(m20::alignment::context().inference_id==23,"publish inherits exact inference id");
     {m20::alignment::PolicyScope nested(24,id);}check(m20::alignment::context().inference_id==23,"nested context restored");}
    check(m20::alignment::context().inference_id==0,"non-policy publications not attributed to stale inference");
    m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase);
    J p={{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},{"layout","B1,signedH1,D1,B2,signedH2,D2"},{"frame","gos_odom"},{"valid",true},{"policy_input",true},{"tracker_applied",true},{"source_valid",true},{"fixture",false},{"epoch","trace_test"},{"source_seq",std::uint64_t(5)},{"publish_seq",std::uint64_t(7)},{"source_stamp_s",100.},{"features",{1.,.16,.5,1.,.15,.8}}};
    check(store.UpdatePacket(p.dump(),"v11_signed_edges_v2",100.1,1.,true),"store admits test source");
    const auto old=store.Read(1.01);p["source_seq"]=std::uint64_t(6);p["publish_seq"]=std::uint64_t(8);p["source_stamp_s"]=100.1;p["features"][2]=.4;
    check(store.UpdatePacket(p.dump(),"v11_signed_edges_v2",100.2,1.1,true),"next source");
    auto now=store.Read(1.11);
    check(old.source.source_seq==5&&old.source.publish_seq==7&&old.features[2]==.5f,"old inference snapshot immutable after new callback");
    check(now.source.source_seq==6&&now.source.publish_seq==8&&now.features[2]==.4f&&now.source.receipt_mono_s==1.1,"metadata/feature copied together");
    check(!store.Read(1.5).valid&&store.Read(1.5).source.source_seq==0,"invalid snapshot never looks like a valid source");
    {m20::alignment::Journal j(base+"_mpsc.jsonl");std::vector<std::thread>workers;
     for(int producer=0;producer<4;++producer)workers.emplace_back([&,producer]{
      for(int i=0;i<100;++i){m20::alignment::Event e;e.kind=m20::alignment::Kind::Decision;e.inference_id=producer*100+i+1;j.put(e);std::this_thread::sleep_for(std::chrono::microseconds(200));}});
     for(auto&w:workers)w.join();}
    auto multi=rows(base+"_mpsc.jsonl");check(multi.back()["complete"]==true&&multi.back()["written"]==400,"all concurrent producer records drained without lock-contention loss");
    std::array<bool,400>ids{};for(auto&j:multi)if(j.at("event")=="policy_command_decision")ids.at(j.at("inference_id").get<unsigned>()-1)=true;
    check(std::all_of(ids.begin(),ids.end(),[](bool b){return b;}),"MPSC records neither duplicated nor torn");
    std::filesystem::remove(base+".jsonl");std::filesystem::remove(base+"_cap.jsonl");
    std::filesystem::remove(base+"_mpsc.jsonl");
    std::cout<<checks<<" alignment trace checks passed\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
