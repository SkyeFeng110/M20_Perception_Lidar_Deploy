#pragma once
#include "common.hpp"
#include <sched.h>
#include <climits>
#include "performance_core_topology.hpp"
namespace m20deploy {
// These units have no role in the LiDAR, PTP, network or vendor control path.
inline const std::set<std::string>& gos_quiet_allowlist(){
 static const std::set<std::string> names={"gdm.service","cups.path","cups.socket","cups.service","cups-browsed.service","colord.service","fwupd.service","whoopsie.service","kerneloops.service"};return names;
}
inline Json gos_resource_profile(const fs::path& file){
 auto j=load(file);require(j.at("schema")==1,"Resource profile schema");
 const std::set<std::string> roles={"sender","reader","registration","lio"};std::set<std::string> seen;
 for(auto&[role,value]:j.at("roles").items()){
  require(roles.count(role),"Unknown perception resource role");seen.insert(role);
  require(value.at("nice").is_number_integer(),"Integer nice required");int nice=value.at("nice");require(nice>=-15&&nice<=0,"Use bounded normal scheduling priority");
  require(value.at("cpus").is_array()&&!value.at("cpus").empty(),"Nonempty CPU list required");std::set<int> cpus;
  for(const auto& c:value.at("cpus")){require(c.is_number_integer(),"Integer CPU required");int cpu=c;require(cpu>=0&&cpu<CPU_SETSIZE&&cpus.insert(cpu).second,"Invalid or duplicate CPU");}
 }
 require(seen==roles,"All four perception roles required");
 if(j.contains("thread_settle_passes"))require(j.at("thread_settle_passes").is_number_integer()&&j.at("thread_settle_passes").get<int>()>=5&&j.at("thread_settle_passes").get<int>()<=100,"Bounded startup settle budget required");
 require(j.at("quiet_units").is_array(),"Quiet unit list required");std::set<std::string> units;
 for(const auto& u:j.at("quiet_units")){auto s=u.get<std::string>();require(gos_quiet_allowlist().count(s)&&units.insert(s).second,"Protected, unknown or duplicate quiet unit: "+s);}
 return j;
}
struct GosThreadState{pid_t tid;std::string ticks;cpu_set_t cpus;int nice;};
inline std::vector<int> gos_cpu_list(const cpu_set_t& cpus){std::vector<int> r;for(int c=0;c<CPU_SETSIZE;++c)if(CPU_ISSET(c,&cpus))r.push_back(c);return r;}
inline GosThreadState gos_thread_state(pid_t tid){
 GosThreadState s{tid,start_ticks(tid),{},0};require(sched_getaffinity(tid,sizeof(s.cpus),&s.cpus)==0,"Read thread affinity");errno=0;s.nice=getpriority(PRIO_PROCESS,tid);require(!errno,"Read thread nice");return s;
}
inline bool gos_owned_matches(const Json& owner){try{return start_ticks(owner.at("pid"))==owner.at("start_ticks").get<std::string>()&&fs::canonical("/proc/"+std::to_string(owner.at("pid").get<pid_t>())+"/exe")==fs::path(owner.at("exe").get<std::string>());}catch(...){return false;}}
inline void gos_validate_owners(const Json& record){
 Json supervisor={{"pid",record.at("supervisor")},{"start_ticks",record.at("start_ticks")},{"exe",record.at("exe")}};
 require(gos_owned_matches(supervisor)&&fs::path(record.at("exe").get<std::string>()).filename()=="m20_deploy","Live native supervisor identity required");
 for(auto role:{"sender","reader","registration","lio"}){
  const auto& owner=record.at(role);require(gos_owned_matches(owner),"Perception PID/start/executable mismatch: "+std::string(role));
  const auto expected=std::string(role)=="lio"?"super_lio_node":std::string("gos6d_")+role;
  require(fs::path(owner.at("exe").get<std::string>()).filename()==expected,"Unexpected perception executable");
  auto stat=read("/proc/"+std::to_string(owner.at("pid").get<pid_t>())+"/stat");std::istringstream fields(stat.substr(stat.rfind(')')+2));char state;pid_t parent;fields>>state>>parent;require(parent==record.at("supervisor").get<pid_t>(),"Perception parent mismatch");
 }
}
inline void gos_validate_big_cpus(const Json& profile){
 std::map<int,m20::cpu_topology::Cpu> cpus;
 for(auto& f:fs::directory_iterator("/sys/devices/system/cpu")){
  auto name=f.path().filename().string();if(name.rfind("cpu",0)!=0||name.size()==3||!std::all_of(name.begin()+3,name.end(),[](unsigned char c){return isdigit(c);}))continue;
  if(!fs::exists(f.path()/"cpu_capacity"))continue;
  int id=std::stoi(name.substr(3));bool online=!fs::exists(f.path()/"online")||trim(read(f.path()/"online"))=="1";
  require(fs::exists(f.path()/"regs/identification/midr_el1"),"Missing ARM core identity");
  cpus[id]={std::stoi(read(f.path()/"cpu_capacity")),std::stoull(trim(read(f.path()/"regs/identification/midr_el1")),nullptr,0),online};
 }
 auto big=m20::cpu_topology::performance_cores(cpus);
 auto allowed=trim(read("/sys/fs/cgroup/cpuset/cpuset.cpus"));require(!allowed.empty(),"Read effective CPU allocation");
 for(const auto& v:profile.at("roles"))for(const auto& c:v.at("cpus")){int cpu=c;require(big.count(cpu),"Requested CPU is not an online measured performance-core model");}
}
inline Json gos_apply_resources(const fs::path& profile_file,const fs::path& record_file,const fs::path& output){
 require(geteuid()==0,"GOS resource allocation requires sudo (negative nice)");require(!fs::exists(output),"Resource receipt already exists");
 auto profile=gos_resource_profile(profile_file),record=load(record_file);gos_validate_owners(record);gos_validate_big_cpus(profile);
 std::map<pid_t,GosThreadState> before;std::map<std::string,GosThreadState> originals;std::set<pid_t> applied;std::vector<std::string> stopped;
 // Capture the original role-wide inheritance state before changing any thread.
 // Reject pre-existing heterogeneous policies: a new thread's original parent
 // policy could otherwise be unknowable during rollback.
 for(auto&[role,target]:profile.at("roles").items()){
  (void)target;pid_t pid=record.at(role).at("pid");auto original=gos_thread_state(pid);originals.emplace(role,original);
  for(auto& thread:fs::directory_iterator("/proc/"+std::to_string(pid)+"/task")){
   auto s=gos_thread_state(std::stoi(thread.path().filename()));require(sched_getscheduler(s.tid)==SCHED_OTHER&&s.nice==original.nice&&CPU_EQUAL(&s.cpus,&original.cpus),"Pre-existing nonuniform thread policy; refusing ambiguous rollback");before.emplace(s.tid,s);
  }
 }
 Json receipt={{"status","applying"},{"motor_commands",0},{"profile_sha256",sha(profile_file)},{"record",record_file.string()},{"profile",profile},{"threads",Json::array()},{"quiet_units",Json::array()}};
 write(output,receipt.dump(2)+"\n");
 try{
  for(const auto& u:profile.at("quiet_units")){
   std::string unit=u;auto state=run({"systemctl","is-active",unit},{},5,true);auto state_name=trim(state.output);require((state.code==0||state.code==3||state.code==4)&&(state_name=="active"||state_name=="inactive"||state_name=="failed"||state_name=="unknown"),"Cannot determine quiet unit state: "+unit);bool active=state_name=="active";
   if(active){stopped.push_back(unit);execute({"systemctl","stop",unit},{},20);auto after=run({"systemctl","is-active",unit},{},5,true);require((after.code==3||after.code==4)&&(trim(after.output)=="inactive"||trim(after.output)=="failed"||trim(after.output)=="unknown"),"Unrelated service did not stop: "+unit);}
   receipt["quiet_units"].push_back({{"unit",unit},{"was_active",active},{"result",active?"stopped":"already_inactive_or_absent"}});
  }
  // A fixed point covers DDS threads created during startup. New threads then
  // inherit the already applied affinity/nice from their creating thread.
  for(int pass=0;pass<profile.value("thread_settle_passes",5);++pass){
   gos_validate_owners(record);bool added=false;
   for(auto&[role,target]:profile.at("roles").items()){
    pid_t pid=record.at(role).at("pid");cpu_set_t cpus;CPU_ZERO(&cpus);for(const auto& c:target.at("cpus"))CPU_SET(c.get<int>(),&cpus);int nice=target.at("nice");
    for(auto& thread:fs::directory_iterator("/proc/"+std::to_string(pid)+"/task")){
     pid_t tid=std::stoi(thread.path().filename());if(applied.count(tid))continue;auto observed=gos_thread_state(tid);require(sched_getscheduler(tid)==SCHED_OTHER,"Perception thread unexpectedly uses real-time scheduling");
     if(!before.count(tid)){auto old=originals.at(role);old.tid=tid;old.ticks=observed.ticks;before.emplace(tid,old);}auto old=before.at(tid);require(old.ticks==observed.ticks,"Thread identity changed during resource apply");applied.insert(tid);added=true;
     require(sched_setaffinity(tid,sizeof(cpus),&cpus)==0,"Apply big-core affinity: "+std::string(strerror(errno)));
     require(setpriority(PRIO_PROCESS,tid,nice)==0,"Apply normal scheduling priority");auto actual=gos_thread_state(tid);
     require(actual.ticks==old.ticks&&CPU_EQUAL(&actual.cpus,&cpus)&&actual.nice==nice,"Resource readback mismatch");
     receipt["threads"].push_back({{"role",role},{"tid",tid},{"start_ticks",old.ticks},{"before_cpus",gos_cpu_list(old.cpus)},{"before_nice",old.nice},{"cpus",gos_cpu_list(actual.cpus)},{"nice",actual.nice},{"scheduler","SCHED_OTHER"}});
    }
   }
   if(!added){receipt["status"]="applied";receipt["applied_mono_s"]=mono();write(output,receipt.dump(2)+"\n");return receipt;}
   std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  throw std::runtime_error("Perception thread set did not settle");
 }catch(const std::exception& e){
  receipt["status"]="failed";receipt["error"]=e.what();receipt["rollback_errors"]=Json::array();
  for(auto&[role,s]:originals)try{
   require(gos_owned_matches(record.at(role)),"Cannot roll back changed process identity");pid_t pid=record.at(role).at("pid");bool settled=false;
   for(int pass=0;pass<5&&!settled;++pass){settled=true;for(auto& thread:fs::directory_iterator("/proc/"+std::to_string(pid)+"/task")){
    try{pid_t tid=std::stoi(thread.path().filename());auto actual=gos_thread_state(tid);if(CPU_EQUAL(&actual.cpus,&s.cpus)&&actual.nice==s.nice)continue;settled=false;
     require(sched_setaffinity(tid,sizeof(s.cpus),&s.cpus)==0&&setpriority(PRIO_PROCESS,tid,s.nice)==0,"Thread rollback failed");
    }catch(const std::exception& err){if(fs::exists(thread.path())){receipt["rollback_errors"].push_back(err.what());settled=false;}}
   }if(!settled)std::this_thread::sleep_for(std::chrono::milliseconds(20));}require(settled,"Rollback thread set did not settle");
  }catch(const std::exception& err){receipt["rollback_errors"].push_back(err.what());}
  for(auto it=stopped.rbegin();it!=stopped.rend();++it)try{execute({"systemctl","start",*it},{},20);}catch(const std::exception& err){receipt["rollback_errors"].push_back(err.what());}
  write(output,receipt.dump(2)+"\n");throw;
 }
}
inline void gos_resources_command(Options& o){auto profile=fs::canonical(o.need("--profile")),record=fs::canonical(o.need("--record"));fs::path output=o.need("--output");auto mac=o.need("--expected-mac");o.finish();board_mac(mac);auto receipt=gos_apply_resources(profile,record,output);std::cout<<"GOS_RESOURCES=PASS threads="<<receipt.at("threads").size()<<" receipt="<<output<<'\n';}
}
