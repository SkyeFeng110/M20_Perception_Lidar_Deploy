#pragma once
#include "common.hpp"
namespace m20deploy {
inline bool diagnostic_switch(const std::string& value) {
 require(value=="on"||value=="off","diagnostics/acceptance must be on or off");
 return value=="on";
}
inline void clear_alignment_diagnostics() {
 require(unsetenv("M20_ALIGNMENT_TRACE_PATH")==0,"Cannot clear optional alignment capture");
 require(unsetenv("M20_ALIGNMENT_MODEL_SHA256")==0,"Cannot clear optional capture identity");
}
inline void configure_alignment_diagnostics(const fs::path& ws,std::string path,bool enabled) {
 clear_alignment_diagnostics();
 if(!enabled){require(path.empty(),"alignment-trace requires diagnostics on");
  std::cout<<"AOS_EXTRA_DIAGNOSTICS=OFF alignment_capture=off safety_preflight=retained\n";return;}
 if(path.empty())path=(ws.parent_path().parent_path()/"artifacts"/("alignment_"+std::to_string(getpid())+"_"+std::to_string(std::chrono::system_clock::now().time_since_epoch().count())+".jsonl")).string();
 require(!fs::exists(path)&&fs::is_directory(fs::path(path).parent_path()),"Alignment capture requires a new file in an existing directory");
 set("M20_ALIGNMENT_TRACE_PATH",path);set("M20_ALIGNMENT_MODEL_SHA256",sha(ws/"policy/model.onnx"));
 std::cout<<"AOS_ALIGNMENT_CAPTURE="<<path<<" scope=received_GOS_packets_actual_actor_and_DDS_commands\n";
}
inline void configure_gos_diagnostics(bool enabled,bool acceptance,int seconds) {
 require(!acceptance||(enabled&&seconds>0),"Explicit acceptance requires diagnostics on and a finite run");
 set("M20_EXTRA_DIAGNOSTICS",enabled?"1":"0");
 std::cout<<"GOS_EXTRA_DIAGNOSTICS="<<(enabled?"ON":"OFF")<<" acceptance="<<(acceptance?"ON":"OFF")<<" source_and_quality_guards=retained\n";
}
}
