#pragma once
#include "common.hpp"
#include <regex>
#include <sched.h>
namespace m20deploy {
// SSH/tmux on this board inherits the little-core mask 0-3. Set placement
// before creating ROS/ORT workers; vendor control retains its own cores 4-5.
inline void aos_control_placement(){
 sched_param normal{};
 require(sched_setscheduler(0,SCHED_OTHER,&normal)==0,"Cannot select normal AOS scheduling");
 cpu_set_t wanted,actual;CPU_ZERO(&wanted);CPU_SET(6,&wanted);CPU_SET(7,&wanted);
 require(sched_setaffinity(0,sizeof(wanted),&wanted)==0,"Cannot place AOS control on CPU 6,7");
 require(setpriority(PRIO_PROCESS,0,-10)==0,"Cannot set AOS control nice=-10");
 require(sched_getaffinity(0,sizeof(actual),&actual)==0&&CPU_EQUAL(&wanted,&actual),"AOS control CPU placement readback mismatch");
 require(getpriority(PRIO_PROCESS,0)==-10,"AOS control nice readback mismatch");
 std::cout<<"AOS_CONTROL_CPU=6,7 scheduler=normal nice=-10 inherited_by=ROS_ORT_and_control_workers\n";
}
inline void gos_manifest(const fs::path&ws){auto m=load(ws/"AOS_RELEASE_MANIFEST.json");require(m.value("observation_source","")=="staircase"&&m.value("observation_topic","")=="/M20_V11_STAIRCASE_PACKET"&&m.value("inference_host","")=="AOS"&&m.value("gos_only_control",false)&&m.contains("build_legacy_v11_bridges")&&m["build_legacy_v11_bridges"]==false,"GOS-isolated AOS manifest required");}
inline bool durable_session(){pid_t pid=getppid();while(pid>1){try{if(trim(read("/proc/"+std::to_string(pid)+"/comm"))=="tmux: server")return true;auto s=read("/proc/"+std::to_string(pid)+"/stat");std::istringstream f(s.substr(s.rfind(')')+2));char state;int parent;require(bool(f>>state>>parent),"proc parent unavailable");require(parent!=pid,"proc parent loop");pid=parent;}catch(...){break;}}return false;}
inline std::string service_property(const std::string&unit,const std::string&key){return trim(checked({"systemctl","show","--property",key,"--value",unit},{},10));}
inline bool active(const std::string&unit){return run({"systemctl","is-active","--quiet",unit},{},10,true).code==0;}
inline bool cgroup_matches(pid_t pid,const std::string&group){std::istringstream f(read("/proc/"+std::to_string(pid)+"/cgroup"));std::string line;while(std::getline(f,line)){auto a=line.find(':'),b=line.find(':',a+1);if(b!=line.npos&&line.substr(b+1)==group)return true;}return false;}
inline void vendor_identity(){
 require(active("rl_deploy.service"),"Vendor rl_deploy inactive");auto group=service_property("rl_deploy.service","ControlGroup");pid_t main=std::stoi(service_property("rl_deploy.service","MainPID"));require(main>1&&kill(main,0)==0&&group.rfind("/system.slice/",0)==0,"Vendor service identity unavailable");size_t workers=0;
 for(auto&f:fs::directory_iterator("/proc")){auto name=f.path().filename().string();if(!std::all_of(name.begin(),name.end(),[](unsigned char c){return isdigit(c);}))continue;try{if(trim(read(f.path()/"comm"))!="rl_deploy")continue;auto exe=fs::canonical(f.path()/"exe");require(exe==fs::path("/opt/robot/share/rl_deploy/bin/rl_deploy")&&cgroup_matches(std::stoi(name),group),"Unknown controller: "+name);++workers;}catch(const fs::filesystem_error&){continue;}}
 require(workers==1,"Exactly one vendor rl_deploy worker required");for(auto&u:{"m20_depth_ecan_bridge.service","m20_gamepad_forwarder.service","m20-gamepad-forwarder.service"})require(!active(u),std::string("Conflicting service active: ")+u);
 require(active("basic_server.service"),"basic_server inactive");auto bg=service_property("basic_server.service","ControlGroup");require(bg.rfind("/system.slice/",0)==0,"basic_server cgroup invalid");std::istringstream f(checked({"ss","-H","-lunp","( sport = :30000 )"},{},10));std::string line,only;int count=0;while(std::getline(f,line))if(!trim(line).empty()){only=line;++count;}require(count==1,"UDP/30000 socket ambiguous");std::regex owner("\"([^\"]+)\",pid=([0-9]+)");std::vector<std::smatch>matches;for(auto i=std::sregex_iterator(only.begin(),only.end(),owner);i!=std::sregex_iterator();++i)matches.push_back(*i);require(matches.size()==1&&matches[0][1]=="basic_server","UDP owner unavailable or unknown");pid_t pid=std::stoi(matches[0][2]);require(fs::canonical("/proc/"+std::to_string(pid)+"/exe")=="/opt/robot/share/basic_server/bin/basic_server"&&cgroup_matches(pid,bg),"UDP/30000 vendor identity mismatch");
 std::cout<<"SDK_PROCESS_IDENTITIES=PASS\n";
}
inline void aos_env(const fs::path&ws,const fs::path&dds){ros_env(ws);require(fs::is_regular_file(dds),"Explicit tested GOS DDS profile required");set("FASTRTPS_DEFAULT_PROFILES_FILE",fs::canonical(dds).string());set("M20_V11_OBSERVATION_SOURCE","staircase");set("M20_IMU_SOURCE","direct");set("M20_GAMEPAD_TRANSPORT","passive");set("M20_GAMEPAD_INTERFACE",env("M20_GAMEPAD_INTERFACE","eth0"));set("M20_REMOTE_CONTROL","gamepad");set("M20_JOINT_STATE_TOPIC","/JOINTS_DATA");set("M20_POLICY_PATH",(ws/"policy/model.onnx").string());auto contract=trim(read(ws/"policy/model.onnx.feature_contract"));require(contract=="v11_signed_edges_v2","GOS contract mismatch");set("M20_V11_FEATURE_CONTRACT",contract);auto expected=read(ws/"policy/model.onnx.sha256").substr(0,64);require(sha(ws/"policy/model.onnx")==expected,"Model checksum mismatch");}
inline void aos_preflight(const fs::path&ws,const fs::path&dds,const fs::path&probe){require(geteuid()==0,"Passive gamepad / UDP owner preflight requires root");gos_manifest(ws);verify_sums(ws);aos_env(ws,dds);auto bin=ws/"install/m20_sdk_deploy/lib/m20_sdk_deploy";execute({(bin/"policy_smoke_test").string(),(ws/"policy/model.onnx").string()},{},60);vendor_identity();execute({probe.string(),"5"},{},15);execute({(bin/"staircase_observation_probe").string()},{},25);execute({(bin/"gamepad_packet_tap_test").string(),"--observe",env("M20_GAMEPAD_INTERFACE")},{},12);std::cout<<"AOS_V11_PREFLIGHT=PASS scope=no_joint_commands implementation=cpp\n";}
inline void aos_watch(Options&o){auto ws=fs::canonical(o.need("--release"));fs::path dds=o.get("--dds-profile",(ws/"gos_transport.xml").string()),watch=fs::canonical(o.need("--watch"));auto expected=o.need("--expected-mac");int seconds=std::stoi(o.get("--seconds","0"));o.finish();require(seconds>=0&&seconds<=120,"watch duration=0 or 1..120");board_mac(expected);gos_manifest(ws);aos_env(ws,dds);auto duration=std::to_string(seconds);execl(watch.c_str(),watch.c_str(),duration.c_str(),nullptr);throw std::runtime_error("watch exec failed");}
inline void aos_control(Options&o,bool control){auto ws=fs::canonical(o.need("--release"));fs::path dds=o.get("--dds-profile",(ws/"gos_transport.xml").string()),probe=o.need("--probe");auto expected_mac=o.need("--expected-mac");auto alignment_path=o.get("--alignment-trace","");o.finish();board_mac(expected_mac);if(!control){aos_preflight(ws,dds,probe);return;}require(durable_session(),"AOS control requires board-local tmux server ancestor");require(isatty(0)&&geteuid()==0,"AOS run requires root terminal");int lock=open("/run/lock/m20-sim2real-control.lock",O_CREAT|O_RDWR,0600);require(lock>=0&&flock(lock,LOCK_EX|LOCK_NB)==0,"Another native controller owns the lock");
 aos_control_placement();
 std::cout<<"确认现场守急停、可靠支撑、摇杆零位、SDK已开，输入 SDK_READY："<<std::flush;std::string answer;std::getline(std::cin,answer);require(answer=="SDK_READY","SDK readiness not confirmed");aos_preflight(ws,dds,probe);std::cout<<"Type AOS_RUN to start the local policy: "<<std::flush;std::getline(std::cin,answer);require(answer=="AOS_RUN","Start not confirmed");set("M20_ENABLE_REAL_ROBOT","I_UNDERSTAND");set("M20_SDK_MODE_CONFIRMED","I_CONFIRMED");set("M20_OFFICIAL_CMD_SILENT_CONFIRMED","I_CONFIRMED");
 if(alignment_path.empty())alignment_path=(ws.parent_path()/"artifacts"/("alignment_"+std::to_string(getpid())+"_"+std::to_string(std::chrono::system_clock::now().time_since_epoch().count())+".jsonl")).string();
 require(!fs::exists(alignment_path)&&fs::is_directory(fs::path(alignment_path).parent_path()),"Alignment capture requires a new file in an existing directory");
 set("M20_ALIGNMENT_TRACE_PATH",alignment_path);set("M20_ALIGNMENT_MODEL_SHA256",sha(ws/"policy/model.onnx"));
 std::cout<<"AOS_ALIGNMENT_CAPTURE="<<alignment_path<<" scope=received_GOS_packets_actual_actor_and_DDS_commands\n";
 auto exe=ws/"install/m20_sdk_deploy/lib/m20_sdk_deploy/rl_deploy";require(chdir(ws.c_str())==0,"release cwd failed");execl(exe.c_str(),exe.c_str(),nullptr);throw std::runtime_error("rl_deploy exec failed");}
inline void check_bundle_candidate(const fs::path& ws) {
 const auto bin=ws/"install/m20_sdk_deploy/lib/m20_sdk_deploy";
 execute({(bin/"policy_bundle_fixture").string(),(ws/"policy/model.onnx").string()},{},60);
 for(const auto& name:{"expire_commit","expire_selection","expire_run","fault_recovery","publisher_expire","publisher_fault"})
  execute({(bin/"policy_bundle_worker_test").string(),name,(ws/"policy/model.onnx").string()},{},60);
 const auto artifacts=ws.parent_path()/"artifacts";
 const auto directory=artifacts/("bundle_checker_build_"+std::to_string(getpid()));
 require(!fs::exists(directory),"Bundle checker artifact directory already exists");
 execute({(bin/"policy_alignment_bundle_checker_test").string(),directory.string()},{},60);
 const auto capture=artifacts/("bundle_runner_build_"+std::to_string(getpid())+".jsonl");
 set("M20_ALIGNMENT_MODEL_SHA256",sha(ws/"policy/model.onnx"));
 execute({(bin/"policy_alignment_bundle_fixture").string(),(ws/"policy/model.onnx").string(),capture.string()},{},60);
 execute({(bin/"policy_alignment_check").string(),capture.string(),capture.string()+".paired.jsonl",(ws/"policy/model.onnx").string()},{},60);
}
inline void aos_build(Options&o){auto ws=fs::canonical(o.need("--release"));int jobs=std::stoi(o.get("--jobs","2"));o.finish();gos_manifest(ws);verify_sums(ws);budget(ws,jobs);build_tool_placement();int lock=open((ws.parent_path().parent_path()/"artifacts/.sim2real-build.lock").c_str(),O_CREAT|O_RDWR,0600);require(lock>=0&&flock(lock,LOCK_EX|LOCK_NB)==0,"Another AOS build owns the lock");ros_env(ws);
 // CMake/ament are build dependencies. No project Shell/Python entry is invoked.
 for(auto&name:{"drdds","M20_sdk_deploy"}){fs::path src=ws/"src"/name,build=ws/"build"/(std::string(name)=="drdds"?"drdds":"m20_sdk_deploy"),prefix=ws/"install"/(std::string(name)=="drdds"?"drdds":"m20_sdk_deploy");Args a={"cmake","-S",src.string(),"-B",build.string(),"-DCMAKE_INSTALL_PREFIX="+prefix.string(),"-DCMAKE_BUILD_TYPE=Release"};if(std::string(name)=="M20_sdk_deploy")a.insert(a.end(),{"-DBUILD_PLATFORM=arm","-DBUILD_REALSENSE_DEPTH_SOURCE=OFF","-DM20_GOS_ONLY_CONTROL=ON","-DBUILD_LEGACY_V11_BRIDGES=OFF"});execute(a,{},180);execute({"cmake","--build",build.string(),"--parallel",std::to_string(jobs)},{},1800);execute({"cmake","--install",build.string()},{},120);ros_env(ws);}
 auto bin=ws/"install/m20_sdk_deploy/lib/m20_sdk_deploy";for(auto&n:{"staircase_packet_test","v11_observation_store_test","v11_riser_extractor_test","gamepad_parse_test","stand_motion_guard_test","policy_alignment_trace_test"})execute({(bin/n).string()},{},30);set("M20_V11_FEATURE_CONTRACT",trim(read(ws/"policy/model.onnx.feature_contract")));execute({(bin/"policy_smoke_test").string(),(ws/"policy/model.onnx").string()},{},60);check_bundle_candidate(ws);auto capture=ws.parent_path()/"artifacts"/("alignment_build_fixture_"+std::to_string(getpid())+".jsonl");execute({(bin/"policy_alignment_fixture").string(),(ws/"policy/model.onnx").string(),capture.string()},{},60);execute({(bin/"policy_alignment_check").string(),capture.string(),capture.string()+".paired.jsonl",(ws/"policy/model.onnx").string()},{},60);std::cout<<"AOS_BUILD=PASS scope=offline_no_joint_commands implementation=cpp\n";close(lock);}
}
