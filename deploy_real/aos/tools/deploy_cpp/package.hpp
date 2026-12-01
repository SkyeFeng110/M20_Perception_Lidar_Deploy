#pragma once
#include "aos.hpp"
#define ORT_API_MANUAL_INIT
#include "onnxruntime_cxx_api.h"
#include <dlfcn.h>
namespace m20deploy {
inline void validate_xml(const fs::path&p){auto xml=read(p);require(xml.size()<1024*1024&&xml.find("<!DOCTYPE")==xml.npos&&xml.find("<!ENTITY")==xml.npos,"DDS XML size/DTD rejected");void*lib=dlopen("libxml2.so.2",RTLD_NOW|RTLD_LOCAL);require(lib,"libxml2 runtime required to validate DDS XML");using Parse=void*(*)(const char*,int,const char*,const char*,int);using Free=void(*)(void*);auto parse=reinterpret_cast<Parse>(dlsym(lib,"xmlReadMemory"));auto free_doc=reinterpret_cast<Free>(dlsym(lib,"xmlFreeDoc"));require(parse&&free_doc,"libxml2 parser unavailable");void*doc=parse(xml.data(),int(xml.size()),p.c_str(),nullptr,2048);require(doc,"Malformed DDS XML");free_doc(doc);require(xml.find("<profiles")!=xml.npos&&xml.find("</profiles>")!=xml.npos,"DDS profile not FastDDS XML");}
inline void validate_model(const fs::path&model,const fs::path&library){
 void* lib=dlopen(library.c_str(),RTLD_NOW|RTLD_LOCAL);require(lib,std::string("Cannot load ONNX Runtime: ")+(dlerror()?"library unavailable":"unknown"));auto base=reinterpret_cast<const OrtApiBase*(*)()>(dlsym(lib,"OrtGetApiBase"));require(base,"OrtGetApiBase unavailable");auto api=base()->GetApi(ORT_API_VERSION);require(api,"ONNX Runtime API mismatch");Ort::InitApi(api);
 Ort::Env environment(ORT_LOGGING_LEVEL_WARNING,"m20_native_package");Ort::SessionOptions options;options.SetIntraOpNumThreads(1);options.SetInterOpNumThreads(1);auto bytes=read(model);Ort::Session session(environment,bytes.data(),bytes.size(),options);Ort::AllocatorWithDefaultOptions allocator;
 require(session.GetInputCount()==1&&session.GetOutputCount()==1,"Model requires one input/output");require(std::string(session.GetInputNameAllocated(0,allocator).get())=="obs"&&std::string(session.GetOutputNameAllocated(0,allocator).get())=="actions","Model tensor names mismatch");auto it=session.GetInputTypeInfo(0),ot=session.GetOutputTypeInfo(0);auto input=it.GetTensorTypeAndShapeInfo(),output=ot.GetTensorTypeAndShapeInfo();require(input.GetShape()==std::vector<int64_t>({1,63})&&output.GetShape()==std::vector<int64_t>({1,16})&&input.GetElementType()==ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT&&output.GetElementType()==ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT,"Expected float32 obs[1,63] -> actions[1,16]");auto meta=session.GetModelMetadata();auto value=meta.LookupCustomMetadataMapAllocated("m20_feature_contract",allocator);require(value&&std::string(value.get())=="v11_signed_edges_v2","Embedded model contract mismatch");
}
inline void copy_tree(const fs::path&src,const fs::path&dst){fs::create_directories(dst);for(auto&f:fs::directory_iterator(src)){auto n=f.path().filename().string();if(n==".git"||n=="__pycache__"||n=="build"||n=="install"||n=="log"||(src.filename()=="onnxruntime"&&n=="x86")||(src.filename()=="M20_sdk_deploy"&&(n=="policy"||n=="M20_description")))continue;auto d=dst/n;if(f.is_symlink()){require(beneath(fs::canonical(f.path()),src),"External symlink in source: "+f.path().string());fs::copy_symlink(f.path(),d);}else if(f.is_directory())copy_tree(f.path(),d);else if(f.is_regular_file())fs::copy_file(f.path(),d);}}
inline void stage_release(const fs::path&root,const fs::path&model,const fs::path&out,const fs::path&dds,const fs::path&ort){
 require(!fs::exists(out)&&!beneath(out,root),"Release output must be new and outside source checkout");require(trim(read(model.string()+".feature_contract"))=="v11_signed_edges_v2","GOS requires signed_edges_v2 contract");validate_model(model,ort);require(fs::is_regular_file(dds),"Tested GOS DDS profile required");validate_xml(dds);fs::create_directories(out);
 try{
  for(auto&n:{"drdds","M20_sdk_deploy"}){copy_tree(root/"src"/n,out/"src"/n);}copy_tree(root/"tools/deploy_cpp",out/"tools/deploy_cpp");fs::create_directories(out/"policy");fs::copy_file(model,out/"policy/model.onnx");fs::copy_file(model.string()+".feature_contract",out/"policy/model.onnx.feature_contract");write(out/"policy/model.onnx.sha256",sha(out/"policy/model.onnx")+"  model.onnx\n");fs::copy_file(dds,out/"gos_transport.xml");
  Json manifest={{"policy_sha256",sha(model)},{"feature_contract","v11_signed_edges_v2"},{"source_policy",model.string()},{"control_started_at_packaging",false},{"control_revision","R7"},{"gamepad_transport","passive"},{"observation_transport","FastDDS"},{"observation_source","staircase"},{"perception_host","GOS"},{"inference_host","AOS"},{"nx_role","ssh_jump_only"},{"gos_only_control",true},{"observation_topic","/M20_V11_STAIRCASE_PACKET"},{"source_root",root.string()},{"source_snapshot","RELEASE_SHA256SUMS"},{"build_legacy_v11_bridges",false},{"commissioning_changed_at_packaging",false},{"gos_dds_profile","gos_transport.xml"},{"deployment_implementation","cpp"},{"target","AOS ROS Foxy native build"}};write(out/"AOS_RELEASE_MANIFEST.json",manifest.dump(2)+"\n");
  std::vector<fs::path>files;for(auto&f:fs::recursive_directory_iterator(out))if(f.is_regular_file()){require(beneath(f.path(),out),"External release symlink");files.push_back(f.path());}std::sort(files.begin(),files.end());std::string sums;for(auto&f:files)sums+=sha(f)+"  "+f.lexically_relative(out).string()+"\n";write(out/"RELEASE_SHA256SUMS",sums);verify_sums(out);std::cout<<manifest.dump(2)<<'\n';
 }catch(...){fs::remove_all(out);throw;}
}
inline void package_command(Options&o,bool upload){auto root=fs::canonical(o.need("--source-root")),model=fs::canonical(o.need("--policy"));fs::path output=o.need("--output"),dds=fs::canonical(o.need("--dds-profile"));struct utsname u{};require(uname(&u)==0,"uname failed");auto arch=std::string(u.machine)=="aarch64"?"arm":"x86";fs::path ort=o.get("--ort-lib",(root/"src/M20_sdk_deploy/third_party/onnxruntime"/arch/"lib/libonnxruntime.so").string());std::string host,config;if(upload){host=o.need("--host");config=o.need("--ssh-config");require(valid_name(host),"Invalid SSH alias");require(fs::is_regular_file(config)&&config.find_first_of(" \n\r\t")==config.npos,"SSH config must be readable without whitespace");}o.finish();stage_release(root,model,output,dds,ort);
 fs::path archive=output.string()+".tar.gz";require(!fs::exists(archive),"Archive already exists");execute({"tar","-C",fs::absolute(output).parent_path().string(),"-czf",fs::absolute(archive).string(),output.filename().string()});auto hash=sha(archive);std::cout<<"AOS_PACKAGE=PASS sha256="<<hash<<"\n";if(!upload)return;
 auto release=output.filename().string();require(valid_name(release),"Invalid release name");fs::path base="/home/user/m20_control",remote=base/"releases"/release,artifact=base/"artifacts"/(release+".tar.gz");auto ssh=[&](Args a){Args cmd={"ssh","-F",config,host,command(a)};return checked(cmd,{},3600);};
 ssh({"test","!","-e",remote.string()});ssh({"test","!","-e",artifact.string()});ssh({"mkdir","-p",(base/"releases").string(),(base/"artifacts").string()});set("SAFEPUSH_SSH","ssh -F "+config);set("SAFEPUSH_SCP","scp -F "+config);execute({"safepush",fs::absolute(archive).string(),host+":"+artifact.string()},{},600);require(sha256_record_matches(ssh({"sha256sum",artifact.string()}),artifact.string(),hash),"Remote archive checksum mismatch");ssh({"tar","--warning=no-timestamp","-xzf",artifact.string(),"-C",(base/"releases").string()});std::cout<<ssh({"cmake","-S",(remote/"tools/deploy_cpp").string(),"-B",(remote/"native_deploy_build").string(),"-DCMAKE_BUILD_TYPE=Release"});std::cout<<ssh({"cmake","--build",(remote/"native_deploy_build").string(),"--target","m20_deploy","--parallel","1"});std::cout<<ssh({(remote/"native_deploy_build/m20_deploy").string(),"verify","--release",remote.string()});std::cout<<"AOS_SOURCE_INSTALL=PASS scope=no_build_no_joint_commands release="<<remote<<'\n';
}
// Immutable recording-only candidate, cloned from the verified on-board release.
// Explicit closure prevents overwriting unrelated field changes or model files.
inline const std::set<std::string>& aos_alignment_patch_members(){
 static const std::set<std::string> members={
  "src/M20_sdk_deploy/run_policy/v11_source_identity.hpp","src/M20_sdk_deploy/run_policy/policy_alignment_trace.hpp",
  "src/M20_sdk_deploy/run_policy/staircase_packet.hpp","src/M20_sdk_deploy/run_policy/v11_observation_store.hpp",
  "src/M20_sdk_deploy/run_policy/v11_observation_bundle.hpp",
  "src/M20_sdk_deploy/run_policy/m20_policy_runner.hpp","src/M20_sdk_deploy/include/types/common_types.h",
  "src/M20_sdk_deploy/interface/robot/robot_interface.h","src/M20_sdk_deploy/interface/robot/hardware/dds_interface.hpp",
  "src/M20_sdk_deploy/interface/robot/hardware/m20_interface.hpp",
  "src/M20_sdk_deploy/state_machine/quadruped_wheel/rl_control_state.hpp","src/M20_sdk_deploy/CMakeLists.txt",
  "src/M20_sdk_deploy/scripts/policy_alignment_trace_test.cpp","src/M20_sdk_deploy/scripts/policy_alignment_check.cpp",
  "src/M20_sdk_deploy/scripts/policy_alignment_fixture.cpp",
  "src/M20_sdk_deploy/scripts/policy_bundle_fixture.cpp",
  "src/M20_sdk_deploy/scripts/policy_alignment_bundle_fixture.cpp",
  "src/M20_sdk_deploy/scripts/policy_alignment_bundle_checker_test.cpp",
  "src/M20_sdk_deploy/scripts/policy_bundle_worker_test.cpp",
  "src/M20_sdk_deploy/scripts/staircase_fsm_no_motor_test.cpp",
  // Keep the native deployment tool's build closure together. For example,
  // aos.hpp uses common.hpp's placement helper and CMake names GOS utilities.
  "tools/deploy_cpp/aos.hpp","tools/deploy_cpp/package.hpp","tools/deploy_cpp/main.cpp",
  "tools/deploy_cpp/CMakeLists.txt","tools/deploy_cpp/README.md","tools/deploy_cpp/common.hpp",
  "tools/deploy_cpp/gos.hpp","tools/deploy_cpp/gos_resources.hpp","tools/deploy_cpp/gos_resources.cpp",
  "tools/deploy_cpp/gos_resources.json","tools/deploy_cpp/gos_reader_repair.cpp",
  "tools/deploy_cpp/capture_window.hpp","tools/deploy_cpp/probe_discovery.hpp",
  "tools/deploy_cpp/executor_probe.cpp","tools/deploy_cpp/gos_alignment_capture.cpp",
  "tools/deploy_cpp/joint_capture.cpp","tools/deploy_cpp/live_watch.cpp",
  "tools/deploy_cpp/packet_metrics.cpp","tools/deploy_cpp/readonly_probe.cpp",
  "tools/deploy_cpp/test_capture_window.cpp","tools/deploy_cpp/test_gos_resources.cpp",
  "tools/deploy_cpp/test_native.cpp","tools/deploy_cpp/test_probe_discovery.cpp"};
 return members;
}
inline void aos_alignment_prepare(Options&o){
 auto base=fs::canonical(o.need("--base"));fs::path out=o.need("--release");auto patch=fs::canonical(o.need("--patch"));auto expected=o.need("--patch-sha256");o.finish();
 gos_manifest(base);verify_sums(base);require(!fs::exists(out)&&!beneath(out,base),"AOS candidate path must be new");
 require(sha(patch)==expected,"AOS alignment patch checksum mismatch");budget(base,1);
 const auto&allowed=aos_alignment_patch_members();
 auto listing=checked({"tar","-tzf",patch.string()});std::istringstream lines(listing);std::set<std::string>members;std::string path;
 while(std::getline(lines,path))require(allowed.count(path)&&members.insert(path).second,"Unexpected/duplicate AOS alignment patch member");
 require(members==allowed,"Incomplete AOS alignment patch");
 std::istringstream types(checked({"tar","-tvzf",patch.string()}));while(std::getline(types,path))require(!path.empty()&&path[0]=='-',"AOS patch must contain regular files only");
 stage_release(base,base/"policy/model.onnx",out,base/"gos_transport.xml",base/"src/M20_sdk_deploy/third_party/onnxruntime/arm/lib/libonnxruntime.so");
 execute({"tar","--warning=no-timestamp","-xzf",patch.string(),"-C",out.string()});
 auto manifest=load(out/"AOS_RELEASE_MANIFEST.json");manifest["alignment_capture"]=true;manifest["base_release"]=base.string();manifest["alignment_patch_sha256"]=expected;
 manifest["base_manifest_sha256"]=sha(base/"RELEASE_SHA256SUMS");write(out/"AOS_RELEASE_MANIFEST.json",manifest.dump(2)+"\n");
 std::vector<fs::path>files;for(auto&f:fs::recursive_directory_iterator(out))if(f.is_regular_file()&&f.path().filename()!="RELEASE_SHA256SUMS")files.push_back(f.path());
 std::sort(files.begin(),files.end());std::string sums;for(auto&f:files)sums+=sha(f)+"  "+f.lexically_relative(out).string()+"\n";write(out/"RELEASE_SHA256SUMS",sums);verify_sums(out);
 std::cout<<"AOS_ALIGNMENT_PREPARE=PASS scope=files_only_no_control_started\n";
}

}
