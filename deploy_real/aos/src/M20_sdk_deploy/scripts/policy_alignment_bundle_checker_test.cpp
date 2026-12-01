// Deterministic no-motor verifier tests. Production Store/guard/trace encoding,
// synthetic actor tensors and DDS rows. No ROS node or hardware interface.
#define main PolicyAlignmentCheckerMain
#include "policy_alignment_check.cpp"
#undef main
#include "policy_alignment_trace.hpp"
#include <algorithm>
#include <filesystem>
#include <sstream>
using namespace m20::v11;
using Event=m20::alignment::Event;
using Kind=m20::alignment::Kind;
static J measurement(double stamp,unsigned seq,unsigned publication,bool edge){
 return {{"schema",1},{"source","gos_staircase"},{"contract","v11_signed_edges_v2"},{"layout","B1,signedH1,D1,B2,signedH2,D2"},
  {"frame","gos_odom"},{"epoch","schema2_checker_no_motor"},{"source_seq",seq},{"publish_seq",publication},{"source_stamp_s",stamp},
  {"features",edge?J::array({1.,.16,.5,1.,.15,.8}):J(Feature{})},{"source_valid",true},{"processing_ok",true},{"valid",true},
  {"policy_input",true},{"observation_status",edge?"stairs_detected":"no_stairs_detected"},{"tracker_applied",true},{"fixture",false}};
}
static J bundle(const J&current,const J&retained=J(),double expiry=0){
 return {{"schema",2},{"current",current},{"retained",retained.is_null()?J():J({{"packet",retained},{"expires_stamp_s",expiry}})}};
}
struct Fixture{
 ObservationStore store{ObservationSource::Staircase};std::vector<J>rows;std::array<float,16>history{};unsigned episode=1,id=0;double last_mono=0;std::uint64_t admitted=0;
 Fixture(){rows.push_back({{"event","capture_start"},{"schema",1},{"capture_scope","synthetic_schema2_checker_no_motor"},{"contract","v11_signed_edges_v2"}});}
 static double wall(double mono){return 10000.+mono-100.;}
 void reset(){++episode;history.fill(0);admitted=store.Read(last_mono).lease.fault_generation;}
 bool update(const std::string&wire,double mono,bool unique=true,const std::string&contract="v11_signed_edges_v2"){
  last_mono=mono;std::uint64_t revision=0;const bool accepted=store.UpdatePacket(wire,contract,wall(mono),mono,unique,&revision);
  const auto s=store.Read(mono);Event e;e.kind=Kind::Packet;e.mono_s=mono;e.wall_s=wall(mono);e.source=s.source;e.accepted=accepted;
  e.update_revision=revision;e.unique_publisher=unique;e.wire_size=wire.size();e.snapshot_revision=s.lease.store_revision;
  std::copy(contract.begin(),contract.end(),e.contract);m20::alignment::reason(e,s.reason);
  if(wire.size()<sizeof(e.wire))std::memcpy(e.wire,wire.data(),wire.size());
  auto j=m20::alignment::encode(e);if(wire.size()<=16384)j["wire"]=wire;rows.push_back(j);return accepted;
 }
 void infer(double selection,double guard_time){
  const auto s=store.Read(selection);Event e;e.kind=Kind::Inference;e.source=s.source;e.lease=s.lease;e.observation_valid=s.valid;
  e.policy_episode=episode;e.inference_id=++id;e.mono_s=selection+.002;e.wall_s=wall(e.mono_s);e.deadline_s=s.steady_deadline_seconds;e.received_6d=s.features;
  e.observation_built=e.inferred=e.action_ready=s.valid;e.infer_start_s=s.valid?selection+.0001:0;e.infer_end_s=s.valid?selection+.001:0;
  e.obs63[6]=.2f;std::copy(history.begin(),history.end(),e.obs63.begin()+41);std::copy(s.features.begin(),s.features.end(),e.obs63.begin()+57);
  for(int k=0;k<16;++k){e.raw_action[k]=e.processed_action[k]=float(id)*.01f+float(k)*.001f;
   e.action_scale[k]=.5f;e.default_pos[k]=.1f;e.policy_index_for_robot[k]=k;
   e.command[k*5]=100;e.command[k*5+2]=5;e.command[k*5+(k%4==3?3:1)]=e.processed_action[k]*.5f+.1f;
  }
  m20::alignment::reason(e,s.valid?"ready":"inference_fault");rows.push_back(m20::alignment::encode(e));
  CommitRequest request{s.lease,s.steady_deadline_seconds,s.valid,admitted};
  const auto result=store.GuardedCommit(request,[&]{return guard_time;},[&](const CommitResult&g){
   Event p=e;p.kind=Kind::Publish;p.guard=g;p.admitted_fault_generation=g.admitted_fault_generation;p.policy_guarded=true;p.mono_s=guard_time+.0002;p.wall_s=wall(p.mono_s);
   p.publish_begin_mono_s=guard_time+.00001;p.publish_duration_s=.00019;
   for(int k=0;k<16;++k){const float dir=k%2?-1.f:1.f,offset=float(k)*.01f;p.hardware_dir[k]=dir;p.hardware_offset[k]=offset;
    p.command[k*5+1]=(e.command[k*5+1]-offset)*dir;p.command[k*5+3]*=dir;p.command[k*5+4]*=dir;}
   rows.push_back(m20::alignment::encode(p));
  });
  Event d=e;d.kind=Kind::Decision;d.guard=result;d.admitted_fault_generation=admitted;d.policy_guarded=true;d.accepted=result.committed;d.mono_s=guard_time+.0003;d.wall_s=wall(d.mono_s);
  m20::alignment::reason(d,result.committed?"policy_command_committed":result.status==LeaseStatus::GeometryExpired?"geometry_expired_discard":"source_or_inference_fault_damping");
  rows.push_back(m20::alignment::encode(d));if(result.committed)history=e.processed_action;
 }
 std::vector<J>finish(){return rows;}
};
static std::vector<J> fixture(){
 Fixture f;const auto first=measurement(10000.,1,1,true);f.update(bundle(first,first,10000.2).dump(),100.);f.infer(100.01,100.015);
 auto retained=first;retained["publish_seq"]=2u;f.update(bundle(measurement(10000.1,2,2,false),retained,10000.2).dump(),100.1);
 f.infer(100.11,100.205);f.infer(100.21,100.215);
 f.update(bundle(measurement(10000.23,3,3,false)).dump(),100.23);f.infer(100.24,100.245);
 f.update("{bad",100.25);f.infer(100.251,100.252);
 f.update(bundle(measurement(10000.26,4,4,false)).dump(),100.26);f.reset();f.infer(100.27,100.275);
 f.update(bundle(measurement(10000.26,4,5,false)).dump(),100.277,false);f.infer(100.278,100.279);
 f.update(bundle(measurement(10000.28,5,6,false)).dump(),100.28);f.reset();f.infer(100.29,100.295);
 auto fault=measurement(10000.30,6,7,false);for(const char*k:{"valid","policy_input","source_valid","processing_ok"})fault[k]=false;fault["observation_status"]="invalid";
 f.update(bundle(fault).dump(),100.30);f.infer(100.301,100.302);
 f.update(bundle(measurement(10000.31,7,8,false)).dump(),100.31);f.reset();f.infer(100.315,100.317);
 f.update(std::string(16385,' '),100.32);f.infer(100.321,100.322);
 f.update(bundle(measurement(10000.33,8,9,false)).dump(),100.33);f.reset();f.infer(100.331,100.333);
 f.update(bundle(measurement(10000.34,9,10,false)).dump(),100.34,true,"wrong_contract");f.infer(100.341,100.342);
 f.update(bundle(measurement(10000.35,10,11,false)).dump(),100.35);f.reset();f.infer(100.351,100.353);
 auto restart=measurement(10000.36,11,12,false);restart["epoch"]="different_epoch";f.update(bundle(restart).dump(),100.36);f.infer(100.361,100.362);
 f.update(bundle(measurement(10000.37,12,13,false)).dump(),100.37);f.infer(100.371,100.372);
 return f.finish();
}
static J&event(std::vector<J>&rows,const std::string&kind,unsigned id){for(auto&j:rows)if(j.at("event")==kind&&j.value("inference_id",0u)==id)return j;throw std::runtime_error("fixture event missing");}
static J&packet(std::vector<J>&rows,unsigned revision){for(auto&j:rows)if(j.at("event")=="gos_packet_received"&&j.at("update_revision")==revision)return j;throw std::runtime_error("fixture packet missing");}
static void write(const std::filesystem::path&path,const std::vector<J>&rows){std::ofstream out(path);for(const auto&j:rows)out<<j.dump()<<'\n';
 const auto count=rows.size()-1;out<<J({{"event","capture_end"},{"submitted",count},{"written",count},{"dropped",0},{"io_or_limit_error",false},{"complete",true}}).dump()<<'\n';}
int main(int argc,char**argv){try{
 if(argc!=2)throw std::runtime_error("usage: policy_alignment_bundle_checker_test NEW_ARTIFACT_DIR");const std::filesystem::path dir=argv[1];std::filesystem::create_directories(dir);
 const auto baseline=fixture();J outcomes=J::array();
 auto run=[&](const std::string&name,std::vector<J>rows,bool pass,const std::string&counter=""){
  const auto path=dir/(name+".jsonl");write(path,rows);std::string arg0="policy_alignment_check",arg1=path.string();char*args[]={arg0.data(),arg1.data()};
  std::ostringstream stdout_text,stderr_text;auto*oldout=std::cout.rdbuf(stdout_text.rdbuf());auto*olderr=std::cerr.rdbuf(stderr_text.rdbuf());
  const int rc=PolicyAlignmentCheckerMain(2,args);std::cout.rdbuf(oldout);std::cerr.rdbuf(olderr);
  J report;try{report=J::parse(stdout_text.str());}catch(...){report={{"error",stderr_text.str()}};}
  std::ofstream(dir/(name+".result.json"))<<report.dump(2)<<'\n';
  const bool observed=rc==0;if(observed!=pass||(!counter.empty()&&report.value(counter,0u)==0))throw std::runtime_error("unexpected verifier result for "+name+": "+report.dump());
  outcomes.push_back({{"case",name},{"exit_code",rc},{"expected_pass",pass},{"verified_counter",counter}});
 };
 run("valid_schema2",baseline,true);
 {auto r=baseline;std::vector<J>updates;for(auto&j:r)if(j.at("event")=="gos_packet_received")updates.push_back(j);std::reverse(updates.begin(),updates.end());unsigned k=0;for(auto&j:r)if(j.at("event")=="gos_packet_received")j=updates[k++];run("journal_packet_reordering",r,true);}
 {auto r=baseline;auto&j=event(r,"policy_inference",1);j["received_6d"]=Feature{};j["actor_6d"]=Feature{};for(int k=57;k<63;++k)j["obs63"][k]=0.;run("arbitrary_zero_rejected",r,false,"wrong_observation_lease");}
 {auto r=baseline;auto&j=event(r,"policy_inference",3);j["received_6d"]=event(r,"policy_inference",2)["received_6d"];j["actor_6d"]=j["received_6d"];for(int k=0;k<6;++k)j["obs63"][57+k]=j["received_6d"][k];j["observation_lease"]["selection"]=2;run("expired_geometry_rejected",r,false,"wrong_observation_lease");}
 {auto r=baseline;event(r,"policy_inference",6)["observation_lease"]["fault_generation"]=0;run("fault_generation_rejected",r,false,"wrong_observation_lease");}
 {auto r=baseline;packet(r,6)["accepted"]=true;run("unique_publisher_rejected",r,false,"store_replay_errors");}
 {auto r=baseline;packet(r,2).erase("update_revision");run("missing_update_revision_rejected",r,false,"store_replay_errors");}
 {auto r=baseline;r.erase(std::remove_if(r.begin(),r.end(),[](const J&j){return j.at("event")=="gos_packet_received"&&j.at("update_revision")==4;}),r.end());run("omitted_rejected_packet_rejected",r,false,"store_replay_errors");}
 {auto r=baseline;auto&j=event(r,"policy_inference",3);for(int k=0;k<16;++k)j["obs63"][41+k]=event(r,"policy_inference",2)["processed_action16"][k];run("discarded_action_history_rejected",r,false,"wrong_committed_history");}
 {auto r=baseline;event(r,"policy_inference",6)["policy_episode"]=1u;run("unrecorded_history_reset_rejected",r,false,"wrong_committed_history");}
 {auto r=baseline;event(r,"policy_command_decision",1)["guard_fault_generation"]=1u;run("guard_generation_rejected",r,false,"wrong_commit_lease");}
 {auto r=baseline;event(r,"joint_command_published",1)["dds_command_16x5"][1]=20.;run("dds_transform_rejected",r,false,"wrong_publication_pairing");}
 {auto r=baseline;r.erase(std::remove_if(r.begin(),r.end(),[](const J&j){return j.at("event")=="joint_command_published"&&j.value("inference_id",0u)==1;}),r.end());run("missing_dds_publication_rejected",r,false,"wrong_publication_pairing");}
 {auto r=baseline;auto p=event(r,"joint_command_published",1);p["inference_id"]=2u;r.push_back(p);run("discarded_actor_publication_rejected",r,false,"wrong_publication_pairing");}
 {auto r=baseline;auto&j=packet(r,2);auto p=J::parse(j.at("wire").get<std::string>());p["retained"]["expires_stamp_s"]=10000.3;j["packet"]=p;j["wire"]=p.dump();j["wire_size"]=j["wire"].get<std::string>().size();run("retained_renewal_rejected",r,false,"store_replay_errors");}
 {auto r=baseline;packet(r,1)["wire_size"]=1u;run("wire_size_rejected",r,false,"store_replay_errors");}
 {auto r=baseline;event(r,"policy_inference",1)["observation_lease"]["wire_schema"]=1;run("wire_dialect_downgrade_rejected",r,false,"wrong_observation_lease");}
 {auto r=baseline;event(r,"joint_command_published",1)["publish_begin_mono_s"]=99.;run("publish_before_guard_rejected",r,false,"wrong_publication_pairing");}
 {auto r=baseline;event(r,"policy_command_decision",1)["admitted_fault_generation"]=1u;run("episode_admission_rejected",r,false,"wrong_commit_lease");}
 {auto r=baseline;auto p=event(r,"joint_command_published",1);const auto&inf=event(r,"policy_inference",5);
  p["inference_id"]=5u;for(const char*k:{"epoch","source_seq","publish_seq","source_stamp_s","receipt_mono_s"})p[k]=inf[k];
  for(int i=0;i<16;++i){const float dir=p["hardware_dir"][i],offset=p["hardware_offset"][i];
   p["dds_command_16x5"][i*5]=0.;p["dds_command_16x5"][i*5+1]=-offset*dir;
   p["dds_command_16x5"][i*5+2]=i%4==3?1.:2.;p["dds_command_16x5"][i*5+3]=0.;p["dds_command_16x5"][i*5+4]=0.;}
  event(r,"policy_command_decision",5)["reason"]="publisher_source_fault_damping";r.push_back(p);run("valid_publisher_fault_damping",r,true);
  r.back()["dds_command_16x5"][0]=100.;run("blocked_actor_disguised_as_damping_rejected",r,false,"wrong_publication_pairing");}
 std::ofstream(dir/"results.json")<<J({{"pass",true},{"scope","production_store_guard_trace_with_synthetic_actor_no_motors"},{"cases",outcomes}}).dump(2)<<'\n';
 std::cout<<"SCHEMA2_CHECKER_PASS cases="<<outcomes.size()<<" no_motors\n";return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
