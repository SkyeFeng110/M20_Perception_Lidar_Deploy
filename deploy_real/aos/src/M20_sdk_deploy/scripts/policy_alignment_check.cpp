// Offline only. Reconstruct the production Store before checking actor input,
// committed action history and the actual DDS command captured by the interface.
#include "v11_observation_store.hpp"
#include "trained_execution_contract.hpp"
#include "m20_flat_reach70395.hpp"
#include <array>
#include <cmath>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>
#ifdef M20_ALIGNMENT_ORT
#include <onnxruntime_cxx_api.h>
#endif
using J=nlohmann::json;
using Snapshot=m20::v11::ObservationSnapshot;
static bool close(double a,double b,double eps=1e-6){return std::isfinite(a)&&std::isfinite(b)&&std::abs(a-b)<=eps;}
static std::string key(const J&j){return j.at("epoch").get<std::string>()+":"+j.at("source_seq").dump()+":"+j.at("publish_seq").dump();}
static bool identity_matches(const J&j,const m20::v11::SourceIdentity&id){
 return j.at("epoch")==std::string(id.epoch.data())&&j.at("source_seq")==id.source_seq&&j.at("publish_seq")==id.publish_seq&&
  close(j.at("source_stamp_s"),id.source_stamp_s,1e-8)&&close(j.at("receipt_mono_s"),id.receipt_mono_s,1e-8);
}
static bool is_bundle(const J&j){return j.contains("observation_lease")&&j.at("observation_lease").value("wire_schema",0)==2;}
static bool damping_publication(const J&j){bool ok=true;const auto&wire=j.at("dds_command_16x5");
 for(int i=0;i<16;++i){const float dir=j.at("hardware_dir")[i],offset=j.at("hardware_offset")[i];
  ok &= close(std::abs(dir),1.)&&std::isfinite(offset)&&close(wire[i*5],0.)&&close(wire[i*5+1],-offset*dir,2e-5)&&
   close(wire[i*5+2],i%4==3?1.:2.)&&close(wire[i*5+3],0.)&&close(wire[i*5+4],0.);
 }return ok;
}
struct Capture{
 J start,end;std::vector<J>packets,publishes;std::map<std::uint64_t,J>inferences,decisions;
 std::uint64_t body_rows=0,duplicates=0;bool invalid_order=false;
};
static Capture read_capture(const char*path){
 std::ifstream in(path);if(!in)throw std::runtime_error("cannot read capture");
 Capture c;std::string line;bool after_end=false;
 while(std::getline(in,line)){auto j=J::parse(line);const auto event=j.at("event").get<std::string>();
  if(after_end)c.invalid_order=true;
  if(event!="capture_start"&&event!="capture_end")++c.body_rows;
  if(event=="capture_start"){if(!c.start.is_null()||c.body_rows)c.invalid_order=true;c.start=j;}
  else if(event=="capture_end"){c.end=j;after_end=true;}
  else if(event=="gos_packet_received")c.packets.push_back(j);
  else if(event=="joint_command_published")c.publishes.push_back(j);
  else if(event=="policy_inference"){if(!c.inferences.emplace(j.at("inference_id").get<std::uint64_t>(),j).second)++c.duplicates;}
  else if(event=="policy_command_decision"){if(!c.decisions.emplace(j.at("inference_id").get<std::uint64_t>(),j).second)++c.duplicates;}
 }return c;
}
struct Replay{
 std::map<std::uint64_t,Snapshot>selected,guarded;std::uint64_t errors=0;std::vector<std::string>details;bool enabled=false;
 void fail(const std::string&s){++errors;if(details.size()<16)details.push_back(s);}
};
struct ReadRequest{std::uint64_t inference_id;double mono,budget;bool guard;};
// Store revisions, rather than journal enqueue order or callback timestamps,
// identify the exact update state observed under the Store mutex.
static Replay replay_bundles(const Capture&c){
 Replay out;std::multimap<std::uint64_t,ReadRequest>requests;
 for(const auto&j:c.packets)out.enabled |= j.contains("packet")&&j.at("packet").is_object()&&j.at("packet").value("schema",0)==2;
 for(const auto&entry:c.inferences)out.enabled |= is_bundle(entry.second);
 if(!out.enabled)return out;
 for(const auto&entry:c.inferences){const auto&j=entry.second;
  try{const auto&l=j.at("observation_lease");
   requests.emplace(l.at("store_revision").get<std::uint64_t>(),ReadRequest{entry.first,l.at("selection_mono_s"),l.at("selection_budget_s"),false});
   const auto d=c.decisions.find(entry.first);
   if(d!=c.decisions.end()&&d->second.at("committed")==true){const auto&v=d->second;
    requests.emplace(v.at("guarded_store_revision").get<std::uint64_t>(),ReadRequest{entry.first,v.at("guard_mono_s"),0,true});}
  }catch(const std::exception&e){out.fail("inference "+std::to_string(entry.first)+" lacks exact replay metadata: "+e.what());}
 }
 std::map<std::uint64_t,const J*>updates;
 for(const auto&j:c.packets)try{const auto revision=j.at("update_revision").get<std::uint64_t>();
  if(!revision||!updates.emplace(revision,&j).second)out.fail("duplicate or zero packet update_revision");
 }catch(const std::exception&e){out.fail(std::string("packet lacks exact replay metadata: ")+e.what());}
 bool grace=false;for(const auto&e:c.inferences)grace|=e.second.at("observation_lease").value("grace_deadline_s",0.)>0;
 m20::v11::ObservationStore store(m20::v11::ObservationSource::Staircase,.3,grace?2.:0.);
 auto read_revision=[&](std::uint64_t revision){const auto range=requests.equal_range(revision);
  for(auto i=range.first;i!=range.second;++i){const auto&q=i->second;auto s=store.Read(q.mono,q.budget);
   (q.guard?out.guarded:out.selected).emplace(q.inference_id,std::move(s));}
  requests.erase(range.first,range.second);
 };
 read_revision(0);std::uint64_t previous=0;
 for(const auto&update:updates){const auto&j=*update.second;
  if(update.first!=previous+1){out.fail("missing Store update before revision "+std::to_string(update.first));break;}previous=update.first;
  try{const auto size=j.at("wire_size").get<std::size_t>();std::string wire;
   if(size>16384)wire.assign(16385,' ');else{wire=j.at("wire").get<std::string>();
    if(wire.size()!=size)throw std::runtime_error("original wire length mismatch");}
   if(!j.at("unique_publisher").is_boolean()||!j.at("accepted").is_boolean())throw std::runtime_error("packet flags must be boolean");
   const bool accepted=store.UpdatePacket(wire,j.at("contract").get<std::string>(),j.at("wall_s"),j.at("mono_s"),j.at("unique_publisher").get<bool>());
   if(accepted!=j.at("accepted").get<bool>())out.fail("Store admission mismatch at revision "+std::to_string(update.first));
   read_revision(update.first);
  }catch(const std::exception&e){out.fail("Store replay failed at revision "+std::to_string(update.first)+": "+e.what());break;}
 }
 if(!requests.empty())out.fail("selection/guard refers to missing Store revision");return out;
}
static bool snapshot_matches(const J&j,const Snapshot&s){const auto&l=j.at("observation_lease");
 bool same=j.at("observation_valid").is_boolean()&&j.at("observation_valid").get<bool>()==s.valid&&identity_matches(j,s.source)&&
  close(l.at("grace_deadline_s"),s.lease.grace_deadline_s,1e-8)&&l.at("flat_scan_active")==s.lease.flat_scan_active&&close(l.at("flat_scan_deadline_s"),s.lease.flat_scan_deadline_s,1e-8)&&
  l.at("wire_schema")==s.lease.wire_schema&&l.at("selection")==int(s.lease.selection)&&l.at("fault_generation")==s.lease.fault_generation&&
  identity_matches(l.at("health_source"),s.lease.health_source)&&close(l.at("health_deadline_s"),s.lease.health_deadline_s,1e-8)&&
  close(l.at("geometry_deadline_s"),s.lease.geometry_deadline_s,1e-8)&&close(j.at("source_deadline_mono_s"),s.steady_deadline_seconds,1e-8);
 for(int i=0;i<6;++i)same &= close(j.at("received_6d")[i],s.features[i]);
 const double selection=l.at("selection_mono_s");same &= std::isfinite(selection)&&selection>=0&&close(l.at("selection_budget_s"),s.lease.selection_budget_s,1e-12);
 if(j.at("inferred")==true)same &= selection<=j.at("infer_start_mono_s").get<double>();return same;
}
int main(int argc,char**argv){try{
 if(argc<2||argc>4)throw std::runtime_error("usage: policy_alignment_check capture.jsonl [paired.jsonl] [model.onnx]");
 const auto c=read_capture(argv[1]);const auto replay=replay_bundles(c);std::map<std::string,J>packets,receipts;std::uint64_t bad_wire=0;
 for(const auto&j:c.packets){if(j.value("accepted",false)&&j.contains("packet")&&j.at("packet").value("schema",0)==1){const auto&p=j.at("packet");packets[key(p)]=p;receipts[key(p)]=j;}else if(!j.value("accepted",false))++bad_wire;}
#ifdef M20_ALIGNMENT_ORT
 Ort::Env env(ORT_LOGGING_LEVEL_WARNING,"alignment_replay");Ort::SessionOptions opt;opt.SetIntraOpNumThreads(1);opt.SetInterOpNumThreads(1);
 std::unique_ptr<Ort::Session>session;if(argc==4)session=std::make_unique<Ort::Session>(env,argv[3],opt);
#else
 if(argc==4)throw std::runtime_error("ONNX replay not compiled in this checker");
#endif
 std::ofstream paired;if(argc>=3){paired.open(argv[2],std::ios::out|std::ios::trunc);if(!paired)throw std::runtime_error("paired output unavailable");}
 std::uint64_t matched=0,unmatched=0,wrong_6d=0,raw_mismatch=0,replayed=0,committed=0,blocked=0,policy_publishes=0,wrong_publish=0,
  missing_decision=0,wrong_transform=0,wrong_lease=0,wrong_history=0,wrong_commit=0,history_checked=0,bundles=0;
 std::uint64_t episode=0,episode_admitted=0;std::array<float,16>history{};
 for(const auto&entry:c.inferences){const auto&j=entry.second;const bool bundle=is_bundle(j);J input_packet;bool same=false;
  if(bundle)++bundles;
  if(replay.enabled){const auto selection=replay.selected.find(entry.first);if(selection==replay.selected.end()){++unmatched;continue;}++matched;
   same=snapshot_matches(j,selection->second);if(!same)++wrong_lease;
   input_packet={{"reconstructed_from_store_revision",j.at("observation_lease").at("store_revision")},{"selection",int(selection->second.selection)},{"features",selection->second.features}};
  }else{const auto i=packets.find(key(j));if(i==packets.end()){++unmatched;continue;}++matched;input_packet=i->second;
   same=close(j.at("source_stamp_s"),input_packet.at("source_stamp_s"),1e-8)&&close(j.at("receipt_mono_s"),receipts.at(key(j)).at("mono_s"),1e-8);
   for(int k=0;k<6;++k)same &= close(j.at("received_6d")[k],input_packet.at("features")[k]);
  }
  if(j.at("observation_built")==true){const bool forward=j.at("obs63")[6].get<double>()>.05f;
   for(int k=0;k<6;++k){const double expected=forward?input_packet.at("features")[k].get<double>():0.;same &= close(j.at("actor_6d")[k],expected)&&close(j.at("obs63")[57+k],expected);}}
  if(!same)++wrong_6d;
  if(j.at("action_ready")==true){bool ok=j.at("observation_built").get<bool>()&&j.at("inferred").get<bool>();double norm=0;
   for(int k=6;k<9;++k){const double v=j.at("obs63")[k];norm+=v*v;}const bool wheel_stop=j.at("wheel_stop_enabled").get<bool>()&&std::sqrt(norm)<.08f;
   const auto processed=m20::flat70395::Process(j.at("raw_action16").get<std::array<float,16>>(),
    j.at("joint_position_policy").get<std::array<float,16>>(),j.at("joint_velocity_policy").get<std::array<float,16>>(),j.at("flat_terrain").get<bool>());
   ok &= !j.at("wheel_stop_enabled").get<bool>();
   if(replay.enabled){const auto&s=replay.selected.at(entry.first);ok &= j.at("flat_scan_available")==s.flat_scan.available&&j.at("flat_terrain")==s.flat_scan.flat;}
   for(int k=0;k<16;++k){
    ok &= close(j.at("processed_action16")[k],processed.history[k],1e-4);
    const int idx=j.at("policy_index_for_robot")[k];if(idx<0||idx>=16)throw std::runtime_error("invalid joint mapping");
    ok &= close(j.at("intended_command_16x5")[k*5+(k%4==3?3:1)],processed.target[idx],2e-5);
   }if(!ok)++wrong_transform;
  }
  const auto d=c.decisions.find(entry.first);if(d==c.decisions.end())++missing_decision;else if(d->second.at("committed")==true)++committed;else ++blocked;
  if(bundle){const auto next_episode=j.at("policy_episode").get<std::uint64_t>();if(!next_episode||next_episode<episode)++wrong_history;
   if(next_episode!=episode){history.fill(0);episode=next_episode;
    if(d!=c.decisions.end())episode_admitted=d->second.at("admitted_fault_generation").get<std::uint64_t>();}
   if(d!=c.decisions.end()&&d->second.at("admitted_fault_generation")!=episode_admitted)++wrong_commit;
   if(j.at("observation_built")==true){++history_checked;bool ok=true;for(int k=0;k<16;++k)ok &= close(j.at("obs63")[41+k],history[k]);if(!ok)++wrong_history;}
   if(d!=c.decisions.end()&&d->second.at("committed")==true){bool ok=j.at("action_ready").get<bool>();const auto guard=replay.guarded.find(entry.first);
    if(guard==replay.guarded.end())ok=false;else{const auto&selected=replay.selected.at(entry.first);const auto now=d->second.at("guard_mono_s").get<double>();
     ok &= d->second.at("policy_guarded")==true&&d->second.at("guard_status")==int(m20::v11::LeaseStatus::Ready)&&guard->second.valid&&
      guard->second.lease.fault_generation==selected.lease.fault_generation&&d->second.at("guard_fault_generation")==guard->second.lease.fault_generation&&
      d->second.at("admitted_fault_generation")==selected.lease.fault_generation&&
      m20::v11::ClassifyLease(selected.lease,selected.steady_deadline_seconds,selected.valid,now)==m20::v11::LeaseStatus::Ready&&now>=j.at("infer_end_mono_s").get<double>();}
    if(!ok)++wrong_commit;history=j.at("processed_action16").get<std::array<float,16>>();
   }
  }
#ifdef M20_ALIGNMENT_ORT
  if(session&&j.at("inferred")==true){auto values=j.at("obs63").get<std::array<float,63>>();std::array<std::int64_t,2>shape{1,63};
   auto memory=Ort::MemoryInfo::CreateCpu(OrtArenaAllocator,OrtMemTypeDefault);auto tensor=Ort::Value::CreateTensor<float>(memory,values.data(),63,shape.data(),2);
   const char*ins[]={"obs"};const char*outs[]={"actions"};auto result=session->Run(Ort::RunOptions{nullptr},ins,&tensor,1,outs,1);auto*a=result[0].GetTensorMutableData<float>();
   bool ok=true;for(int k=0;k<16;++k)ok &= close(a[k],j.at("raw_action16")[k],1e-4);++replayed;if(!ok)++raw_mismatch;
  }
#endif
  if(paired)paired<<J({{"input_packet",input_packet},{"inference",j},{"decision",d==c.decisions.end()?J():d->second},{"input_aligned",same}}).dump()<<'\n';
 }
 std::map<std::uint64_t,unsigned>pubcount;
 for(const auto&j:c.publishes){const auto id=j.at("inference_id").get<std::uint64_t>();if(!id)continue;++policy_publishes;++pubcount[id];
  const auto i=c.inferences.find(id),d=c.decisions.find(id);if(i==c.inferences.end()||d==c.decisions.end()){++wrong_publish;continue;}
  if(d->second.at("committed")==true){bool ok=i->second.at("action_ready").get<bool>()&&key(j)==key(i->second);const auto&cmd=i->second.at("intended_command_16x5");const auto&wire=j.at("dds_command_16x5");
   for(int k=0;k<16;++k){const float dir=j.at("hardware_dir")[k],offset=j.at("hardware_offset")[k];ok &= close(std::abs(dir),1.);
    for(int column=0;column<5;++column){float expected=cmd[k*5+column];if(column==1)expected=(expected-offset)*dir;else if(column==3||column==4)expected*=dir;ok &= close(wire[k*5+column],expected,2e-5);}}
   if(is_bundle(i->second)){
    const double begin=j.at("publish_begin_mono_s"),duration=j.at("publish_duration_s"),returned=j.at("mono_s");
    ok &= j.at("policy_guarded")==true&&j.at("guarded_store_revision")==d->second.at("guarded_store_revision")&&
     close(j.at("guard_mono_s"),d->second.at("guard_mono_s"),1e-12)&&j.at("guard_fault_generation")==d->second.at("guard_fault_generation")&&
     j.at("admitted_fault_generation")==d->second.at("admitted_fault_generation")&&j.at("guard_status")==int(m20::v11::LeaseStatus::Ready)&&
     std::isfinite(begin)&&std::isfinite(duration)&&duration>=0&&begin>=j.at("guard_mono_s").get<double>()&&
     close(returned,begin+duration,1e-8)&&returned<=d->second.at("mono_s").get<double>();
   }
   if(!ok)++wrong_publish;
  }else if(is_bundle(i->second)){
   const auto reason=d->second.at("reason").get<std::string>();
   if((reason!="source_or_inference_fault_damping"&&reason!="publisher_source_fault_damping")||
      key(j)!=key(i->second)||!damping_publication(j))++wrong_publish;
  }
 }
 for(const auto&d:c.decisions){if(d.second.at("committed")==true&&pubcount[d.first]!=1)++wrong_publish;if(!c.inferences.count(d.first))++wrong_publish;
  const auto i=c.inferences.find(d.first);if(i!=c.inferences.end()&&is_bundle(i->second)&&d.second.at("committed")==false){
   const auto reason=d.second.value("reason","");
   if(pubcount[d.first]>1||((reason=="geometry_expired_discard"||reason=="publisher_geometry_expired_discard")&&pubcount[d.first]))++wrong_publish;
  }}
 const auto&end=c.end;const bool complete=!c.start.is_null()&&!end.is_null()&&end.value("complete",false)&&!c.invalid_order&&!c.duplicates&&end.at("dropped")==0&&
  end.at("io_or_limit_error")==false&&end.at("submitted")==c.body_rows&&end.at("written")==c.body_rows;
 const bool pass=complete&&matched>0&&!unmatched&&!wrong_6d&&!wrong_publish&&!raw_mismatch&&!missing_decision&&!wrong_transform&&!replay.errors&&!wrong_lease&&!wrong_history&&!wrong_commit;
 J report={{"pass",pass},{"scope","recorded_data_alignment_not_physical_stair_acceptance"},{"capture_complete",complete},{"gos_packets",c.packets.size()},
  {"rejected_or_bad_packets",bad_wire},{"inferences",c.inferences.size()},{"matched",matched},{"unmatched",unmatched},{"wrong_6d",wrong_6d},{"committed",committed},{"blocked",blocked},
  {"policy_publications",policy_publishes},{"wrong_publication_pairing",wrong_publish},{"missing_decision",missing_decision},{"onnx_replayed",replayed},{"raw_action_mismatch",raw_mismatch},
  {"wrong_action_transform",wrong_transform},{"schema2_inferences",bundles},{"store_replay_errors",replay.errors},{"store_replay_details",replay.details},{"wrong_observation_lease",wrong_lease},
  {"history_checked",history_checked},{"wrong_committed_history",wrong_history},{"wrong_commit_lease",wrong_commit},{"legacy_history_check_skipped",bundles!=c.inferences.size()},{"onnx_replay_skipped",argc!=4}};
 std::cout<<report.dump(2)<<'\n';return pass?0:1;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 2;}}
